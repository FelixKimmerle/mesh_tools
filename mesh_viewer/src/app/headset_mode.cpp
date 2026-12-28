#include "headset_mode.hpp"

#include "core/generators/surface_generators.hpp"
#include "immersive/headset/scene_probe.hpp"
#include "render/png.hpp"
#include "viewer_log.hpp"
#include "vulkan/context.hpp"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <exception>
#include <format>
#include <numbers>
#include <thread>
#include <utility>

namespace mesh_tools::viewer
{

using Eigen::Isometry3d;
using Eigen::Quaterniond;
using Eigen::Vector3d;
using headset::HeadsetRuntime;
using headset::HeadsetSession;
using headset::HeadsetUnavailable;
using headset::MonitorView;
using headset::Placement;
using headset::SceneHands;

namespace
{

constexpr auto search_interval = std::chrono::seconds(2);
constexpr double hint_seconds = 25.0; // that they are shown in the beginning

std::unique_ptr<GpuMesh> shape(const VulkanContext& ctx, const proc::Mesh64& mesh)
{
    return std::make_unique<GpuMesh>(
        ctx, build_mesh_geometry(mesh, proc::TopologyMode::Boundary, /*origin=*/Vector3d::Zero()));
}

void add_line(std::vector<WireVertex>& out, const Eigen::Vector3f& a, const Eigen::Vector3f& b)
{
    const std::array<float, 3> p{a.x(), a.y(), a.z()}, q{b.x(), b.y(), b.z()};
    out.push_back({p, p, q});
    out.push_back({q, q, p});
}

Buffer line_buffer(const VulkanContext& ctx, const std::vector<WireVertex>& lines)
{
    Buffer buffer(ctx, lines.size() * sizeof(WireVertex), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT,
                  VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
    buffer.write(lines.data(), lines.size() * sizeof(WireVertex));
    return buffer;
}

// What a hand looks like, by what it is doing.
std::array<float, 4> hand_color(SceneHands::Activity activity)
{
    switch (activity)
    {
    case SceneHands::Activity::InReach:
        return {0.30f, 0.72f, 0.95f, 1.0f};
    case SceneHands::Activity::Armed:
        return {1.00f, 0.70f, 0.15f, 1.0f};
    case SceneHands::Activity::Holding:
        return {0.30f, 0.88f, 0.42f, 1.0f};
    case SceneHands::Activity::Pointing:
        return {0.80f, 0.86f, 0.92f, 1.0f};
    case SceneHands::Activity::Idle:
        break;
    }
    return {0.55f, 0.58f, 0.62f, 1.0f};
}

// Lines on the background of this view: light on dark, dark on light.
std::array<float, 4> line_color(const RenderSettings& settings, float opacity)
{
    const auto& bg = settings.background;
    const bool bright = 0.3f * bg[0] + 0.6f * bg[1] + 0.1f * bg[2] > 0.5f;
    return bright ? std::array<float, 4>{0.15f, 0.18f, 0.22f, opacity}
                  : std::array<float, 4>{0.62f, 0.70f, 0.76f, opacity};
}

Isometry3d mix(const Isometry3d& a, const Isometry3d& b, double t)
{
    Isometry3d out = Isometry3d::Identity();
    out.linear() = Quaterniond(a.linear()).slerp(t, Quaterniond(b.linear())).toRotationMatrix();
    out.translation() = a.translation() + t * (b.translation() - a.translation());
    return out;
}

bool same(const Placement& a, const Placement& b)
{
    return a.scale == b.scale && a.position == b.position && a.rotation.coeffs() == b.rotation.coeffs();
}

} // namespace

HeadsetMode::HeadsetMode(const VulkanContext& ctx, const Scene& scene) : m_ctx(ctx), m_scene(scene)
{
}

HeadsetMode::~HeadsetMode()
{
    stop();
    if (m_search.valid()) // not while the program ends around it, but do not hang either
    {
        m_search.wait_for(std::chrono::seconds(2));
    }
}

void HeadsetMode::set_enabled(bool enabled)
{
    if (enabled && !m_wanted)
    {
        panel_open = m_focus_panel = true;
        m_problem.clear();
        m_next_search = {};
        HeadsetRuntime::keep_quiet();
        viewer_log.info("VR: looking for a headset");
    }
    m_wanted = enabled;
}

void HeadsetMode::next_monitor_view()
{
    settings.monitor =
        static_cast<MonitorView>((static_cast<int>(settings.monitor) + 1) % (static_cast<int>(MonitorView::Scene) + 1));
}

void HeadsetMode::load_settings(const std::filesystem::path& file, bool save)
{
    m_settings_file = save ? file : std::filesystem::path();
    settings = headset::load_headset_settings(file);
    m_saved = settings;
}

void HeadsetMode::save_settings()
{
    if (!m_settings_file.empty() && settings != m_saved)
    {
        headset::save_headset_settings(settings, m_settings_file);
        m_saved = settings;
        viewer_log.info("Saved the VR settings to {}", m_settings_file.string());
    }
}

// =============================================================================
// Connection
// =============================================================================

bool HeadsetMode::running() const
{
    return m_session && m_session->running();
}

bool HeadsetMode::worn() const
{
    return m_session && m_seen && m_state != HeadsetSession::State::Idle;
}

void HeadsetMode::fail(const std::string& message)
{
    if (message != m_problem) // (not with every attempt)
    {
        viewer_log.warning("VR: {}", message);
        m_problem = message;
    }
    m_next_search = Clock::now() + search_interval;
}

void HeadsetMode::start(std::unique_ptr<HeadsetRuntime> runtime)
{
    if (!m_ball)
    {
        m_ball = shape(m_ctx, proc::gen::uv_sphere(48, 24));
        m_ring = shape(m_ctx, proc::gen::torus(1.0, 0.09, 64, 16));
        m_box = shape(m_ctx, proc::gen::box({-0.5, -0.5, -0.5}, {0.5, 0.5, 0.5}, 1, 1, 1));
        std::vector<WireVertex> lines;
        add_line(lines, Eigen::Vector3f::Zero(), -Eigen::Vector3f::UnitZ());
        m_ray = line_buffer(m_ctx, lines);
        lines.clear();
        constexpr int half = 6; // 6 m x 6 m
        for (int i = -half; i <= half; ++i)
        {
            const float at = 0.5f * float(i), end = 0.5f * float(half);
            add_line(lines, {at, 0.0f, -end}, {at, 0.0f, end});
            add_line(lines, {-end, 0.0f, at}, {end, 0.0f, at});
        }
        m_floor = line_buffer(m_ctx, lines);
        m_floor_vertices = static_cast<uint32_t>(lines.size());
    }
    m_session = std::make_unique<HeadsetSession>(m_ctx, std::move(runtime), settings.resolution);
    create_renderers();
    m_tools = std::make_unique<HeadsetTools>(m_ctx);
    m_resize = false;
    m_state = HeadsetSession::State::Idle;
    m_seen = m_placed = false;
    m_frames = m_late = 0;
    m_seconds_per_frame = m_seconds = m_tunnel = 0.0;
    m_problem.clear();
    const headset::HeadsetInfo& info = m_session->info();
    viewer_log.info("VR: connected to {} ({}), {}x{} per eye", info.headset, info.runtime, info.eye_width,
                    info.eye_height);
}

void HeadsetMode::create_renderers()
{
    m_ctx.wait_idle();
    m_msaa = settings.msaa_samples;
    m_drawn = false;
    for (auto& eye : m_eyes)
    {
        eye = std::make_unique<ViewportRenderer>(m_ctx, static_cast<VkSampleCountFlagBits>(m_msaa));
        eye->resize(m_session->info().eye_width, m_session->info().eye_height);
    }
}

void HeadsetMode::resize_pictures()
{
    m_session->set_resolution(settings.resolution);
    create_renderers();
    const headset::HeadsetInfo& info = m_session->info();
    viewer_log.info("VR: {}x{} per eye", info.eye_width, info.eye_height);
}

void HeadsetMode::stop()
{
    if (!m_session)
    {
        return;
    }
    if (m_frames > 30)
    {
        const HeadsetStatus s = status();
        viewer_log.info("VR: {} pictures, {:.0f} per second at the end, {} late, GPU {:.1f} ms", m_frames,
                        s.pictures_per_second, s.late, s.gpu_ms);
    }
    m_ctx.wait_idle();
    m_session.reset();
    m_eyes = {};
    m_tools.reset();
    m_drawn = m_seen = m_placed = false;
    m_steady_eye.reset();
    m_hands.forget_parts_if([](ObjectId) { return true; });
    m_hands.forget_history();
}

bool HeadsetMode::update()
{
    if (!m_wanted)
    {
        const bool was_on = m_session != nullptr;
        stop();
        if (was_on)
        {
            viewer_log.info("VR: off");
        }
        if (m_search.valid() && m_search.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
        {
            m_search = {}; // found too late
        }
        return was_on;
    }
    if (m_session)
    {
        const HeadsetSession::State before = m_state;
        try
        {
            m_state = m_session->poll();
        }
        catch (const std::exception& e)
        {
            viewer_log.warning("VR: {}", e.what());
            m_state = HeadsetSession::State::Lost;
        }
        if (m_state == before)
        {
            return false;
        }
        if (m_state == HeadsetSession::State::Lost)
        {
            stop();
            fail("The connection to the headset was lost.");
        }
        else if (m_state == HeadsetSession::State::Ended)
        {
            m_wanted = false; // (closed in the headset)
        }
        else if (before == HeadsetSession::State::Idle && m_hands.untouched())
        {
            m_placed = false; // put on (again), maybe somewhere else
            m_seconds = 0.0;
        }
        return true;
    }
    if (m_search.valid())
    {
        if (m_search.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        {
            return false;
        }
        const std::string before = m_problem;
        try
        {
            start(m_search.get());
        }
        catch (const std::exception& e)
        {
            stop();
            fail(e.what());
            const auto* unavailable = dynamic_cast<const HeadsetUnavailable*>(&e);
            if (unavailable && unavailable->reason == HeadsetUnavailable::Reason::Unsuitable)
            {
                m_wanted = false; // trying again would change nothing
            }
        }
        return m_session || !m_wanted || m_problem != before;
    }
    if (Clock::now() >= m_next_search)
    {
        // On its own thread, which nobody waits for: a runtime may take its time to start.
        std::packaged_task<std::unique_ptr<HeadsetRuntime>()> task(&HeadsetRuntime::find);
        m_search = task.get_future();
        std::thread(std::move(task)).detach();
    }
    return false;
}

// =============================================================================
// The headset's pictures
// =============================================================================

void HeadsetMode::move_parts(ViewDrawLists& lists) const
{
    const auto& parts = m_hands.parts();
    if (parts.empty())
    {
        return;
    }
    const auto move = [&](auto& items) {
        for (auto& item : items)
        {
            if (const auto it = parts.find(item.object); it != parts.end())
            {
                item.model = (it->second.matrix() * item.model.template cast<double>()).template cast<float>();
            }
        }
    };
    move(lists.items);
    move(lists.glyphs);
    move(lists.highlight);
    move(lists.marks);
}

void HeadsetMode::move_parts(std::vector<LabelSource>& sources) const
{
    for (LabelSource& source : sources)
    {
        if (const auto it = m_hands.parts().find(source.object); it != m_hands.parts().end())
        {
            source.model = (it->second.matrix() * source.model.cast<double>()).cast<float>();
        }
    }
}

// `lists`: with all parts in their places.
headset::SceneProbe HeadsetMode::probe(const View& view, const ViewDrawLists& lists) const
{
    headset::SceneProbe out = headset::make_probe(lists.items, m_hands.parts(), 1.0f - view.settings.explode_value(),
                                                  m_bounds.first.cast<double>(), double(m_bounds.second));
    out.part_sphere = [this](ObjectId id) -> std::pair<Vector3d, double> {
        const SceneObject* object = m_scene.find(id);
        return object ? std::pair{Vector3d(object->world_center().cast<double>()), double(object->world_radius())}
                      : std::pair{Vector3d(Vector3d::Zero()), 0.0};
    };
    return out;
}

headset::ClipRange HeadsetMode::clip(const Vector3d& eye) const
{
    return headset::clip_range(m_hands.placement(), eye, m_bounds.first.cast<double>(), m_bounds.second);
}

// In front of the viewer, if it is not there yet or a different scene was loaded.
void HeadsetMode::place_scene(const View& view, const headset::SceneProbe& probe)
{
    if (m_bounds.second <= 0.0f)
    {
        m_placed = false;
        return;
    }
    if (!m_placed)
    {
        if (!m_spectator) // (else the view's camera is not the user's)
        {
            m_facing = headset::upright_as_seen(view.camera.orientation);
        }
        m_hands.settings = settings.hands;
        m_hands.place(m_frame.head, m_facing, probe);
        m_placed = true;
    }
}

// What the hands do with the menu and the scene.
HeadsetMode::Done HeadsetMode::use_hands(const Shown& shown, const headset::SceneProbe& probe)
{
    Done done;
    m_hands.settings = settings.hands;
    m_tools->use_panel(m_frame.dt, m_frame.head, m_frame.hands, m_hands);
    for (size_t i = 0; i < 2; ++i)
    {
        m_frame.hands[i].busy = m_tools->panel.has(i);
    }
    SceneHands::Feedback feedback = m_hands.update(m_frame.dt, m_frame.head, m_frame.hands, probe);
    done.click = feedback.click;

    const HeadsetStatus now = status();
    const HeadsetMenuActions menu = m_tools->draw_menu(m_frame.dt,
                                                       {.settings = settings,
                                                        .status = now,
                                                        .view = shown.view,
                                                        .colored = shown.colored,
                                                        .time = shown.time,
                                                        .can_undo = m_hands.can_undo(),
                                                        .labels_waiting = m_labels_waiting},
                                                       feedback.pulse);
    if (menu.place)
    {
        m_hands.bring_back(m_frame.head, probe);
    }
    if (menu.undo)
    {
        m_hands.undo(probe);
    }
    if (menu.return_parts)
    {
        m_hands.return_parts();
    }
    if (menu.true_size)
    {
        m_hands.true_size(*menu.true_size, m_frame.head, probe);
    }
    m_resize = m_resize || menu.resolution;
    done.time_step = menu.time_step;
    for (int i = 0; i < 2; ++i)
    {
        if (feedback.pulse[size_t(i)] > 0.0f)
        {
            m_session->vibrate(i, feedback.pulse[size_t(i)], 0.03f);
        }
    }
    return done;
}

// ID labels, and what stands beside the hands.
void HeadsetMode::write_texts(const Shown& shown, const headset::SceneProbe& probe)
{
    HeadsetTools::Texts texts;
    const RenderSettings& look = shown.view.settings;
    if (look.labels.any() && !shown.labels.empty())
    {
        std::vector<SpatialLabelRequest::Pointed> pointed;
        for (size_t i = 0; i < 2 && settings.label_pointed; ++i)
        {
            if (const auto& hit = m_hands.looks()[i].hit)
            {
                pointed.push_back({hit->part, hit->face});
            }
        }
        const Placement& place = m_hands.placement();
        SpatialLabelRequest request;
        request.sources = shown.labels;
        request.selection = shown.selection;
        request.pointed = pointed;
        request.settings = &look.labels;
        request.shrink = 1.0f - look.explode_value();
        request.eye = place.to_scene(m_frame.head.translation());
        request.up = place.rotation.conjugate() * Vector3d::UnitY();
        request.text_angle *= double(look.labels.font_size / IdLabelSettings{}.font_size);
        texts.labels = compute_spatial_labels(request);
    }
    m_labels_waiting = texts.labels.waiting_for_topology;

    m_seconds += m_frame.dt;
    const bool hints =
        settings.hints == headset::Hints::Always ||
        (settings.hints == headset::Hints::WithMenu && (m_tools->panel.open() || m_seconds < hint_seconds));
    const bool object = m_hands.is_object(m_frame.head, probe);
    const bool holds = std::any_of(m_hands.looks().begin(), m_hands.looks().end(),
                                   [](const SceneHands::Look& look) { return look.scene; });
    for (size_t i = 0; i < 2; ++i)
    {
        if (hints)
        {
            texts.cards[i] = control_hints(i, settings, {holds, m_hands.looks()[i].scene, object});
        }
        if (m_hands.zoom() && m_hands.zoom()->hands[i])
        {
            const double percent = 100.0 * m_hands.magnification(probe);
            texts.captions[i] = percent < 10.0 ? std::format("{:.1f} %", percent) : std::format("{:.0f} %", percent);
        }
    }
    m_tools->draw_texts(m_frame.dt, std::move(texts));

    // The view narrows quickly, and opens again a bit slower.
    const double wanted = settings.comfort == headset::Comfort::Off ? 0.0 : m_hands.motion();
    m_tunnel += (1.0 - std::exp(-m_frame.dt / (wanted > m_tunnel ? 0.12 : 0.3))) * (wanted - m_tunnel);
    m_tunnel = m_tunnel < 0.01 && wanted == 0.0 ? 0.0 : m_tunnel;
}

Tunnel HeadsetMode::tunnel(const View& view, size_t eye) const
{
    Tunnel out;
    out.strength = static_cast<float>(m_tunnel);
    out.radius = settings.comfort == headset::Comfort::Strong ? 0.42f : 0.75f;
    out.eye = m_frame.eyes[eye].pose.cast<float>();
    std::copy_n(view.settings.background.begin(), 3, out.background.begin());
    out.line = line_color(view.settings, 0.35f);
    return out;
}

HeadsetMode::Done HeadsetMode::frame(Shown shown)
{
    if (!running())
    {
        return {};
    }
    const View& view = shown.view;
    ViewDrawLists& lists = shown.lists;
    try
    {
        if (std::exchange(m_resize, false))
        {
            resize_pictures();
        }
        else if (m_msaa != settings.msaa_samples)
        {
            create_renderers();
        }
        std::optional<headset::HeadsetFrame> f = m_session->begin_frame();
        if (!f)
        {
            return {};
        }
        ++m_frames;
        if (f->dt > 0.0)
        {
            m_seconds_per_frame += (m_frames < 10 ? 0.5 : 0.03) * (f->dt - m_seconds_per_frame);
            m_late += m_frames > 30 && f->dt > 1.5 * f->period ? 1 : 0;
        }
        Done done;
        if (f->valid)
        {
            const std::pair<Eigen::Vector3f, float> before = m_bounds;
            m_bounds = m_scene.bounds_or_all(&view).value_or(std::pair{Eigen::Vector3f(Eigen::Vector3f::Zero()), 0.0f});
            const float ratio = m_bounds.second / std::max(before.second, 1e-30f);
            const bool other = m_bounds != before;
            const bool another_scene =
                ratio > 3.0f || ratio < 0.33f || (m_bounds.first - before.first).norm() > 3.0f * before.second;
            if (other && (m_hands.untouched() || another_scene))
            {
                m_placed = false;
            }
            if (other && another_scene)
            {
                m_hands.forget_history();
            }
            m_hands.forget_parts_if([this](ObjectId id) { return !m_scene.contains(id); });

            m_frame = *f;
            m_seen = true;
            const headset::SceneProbe finder = probe(view, lists);
            place_scene(view, finder);
            done = use_hands(shown, finder);
            move_parts(shown.labels);
            write_texts(shown, finder);
        }

        move_parts(lists);
        RoomItems room;
        if (m_seen)
        {
            add_floor(view, lists.marks);
            add_hands(view, room);
            m_tools->add(m_hands.placement(), m_frame.head, m_frame.hands, /*labels=*/true, room, lists.marks);
        }
        const std::array<VkImage, 2> images{m_eyes[0]->image(), m_eyes[1]->image()};
        m_session->end_frame(*f, images, [&](VkCommandBuffer cb) {
            m_tools->record(cb);
            for (size_t i = 0; i < 2; ++i)
            {
                const headset::EyeView& eye = f->eyes[i];
                const Frustum frustum = headset::eye_frustum(eye, m_hands.placement(), clip(eye.pose.translation()));
                room.tunnel = tunnel(view, i);
                m_eyes[i]->record(cb, frustum, lists.items, lists.glyphs, lists.highlight, view.settings, lists.marks,
                                  room);
            }
            m_drawn = true;
        });
        done.draw_window = !f->draw || m_frames % uint64_t(std::max(settings.monitor_interval, 1)) == 0;
        return done;
    }
    catch (const std::exception& e)
    {
        viewer_log.warning("VR: {}", e.what());
        stop();
        fail("The connection to the headset was lost.");
        return {};
    }
}

// =============================================================================
// Things in the room
// =============================================================================

DrawItem HeadsetMode::prop(const GpuMesh& mesh, const Isometry3d& pose, const Vector3d& offset, const Vector3d& size,
                           const std::array<float, 4>& color) const
{
    Eigen::Matrix4f local = Eigen::Matrix4f::Identity();
    local.topLeftCorner<3, 3>() = size.cast<float>().asDiagonal();
    local.topRightCorner<3, 1>() = offset.cast<float>();
    DrawItem item;
    item.mesh = &mesh;
    item.model = m_hands.placement().model_of(pose) * local;
    item.color = color;
    return item;
}

void HeadsetMode::add_floor(const View& view, std::vector<MarkItem>& marks) const
{
    if (!settings.floor)
    {
        return;
    }
    MarkItem floor;
    floor.vertices = &m_floor;
    floor.count = m_floor_vertices;
    floor.edges = floor.smooth = true;
    floor.color = line_color(view.settings, 0.22f);
    floor.size = 1.5f;
    floor.model = m_hands.placement().model_of(Isometry3d::Identity());
    marks.push_back(floor);
}

void HeadsetMode::add_hands(const View& view, RoomItems& room) const
{
    const Placement& place = m_hands.placement();
    const auto dot = [&](const Vector3d& at, double size, const std::array<float, 4>& color) {
        Isometry3d pose = Isometry3d::Identity();
        pose.translation() = at;
        size *= std::max(0.4, (at - m_frame.head.translation()).norm()); // as large from everywhere
        room.props.push_back(prop(*m_ball, pose, Vector3d::Zero(), {size, size, size}, color));
    };
    for (size_t i = 0; i < 2; ++i)
    {
        const headset::HandState& hand = m_frame.hands[i];
        if (!hand.tracked)
        {
            continue;
        }
        const SceneHands::Look& look = m_hands.looks()[i];
        const std::array<float, 4> color = hand_color(look.activity);
        // A handle in the palm, and a ring in front of it around what the hand would take.
        room.props.push_back(
            prop(*m_ball, hand.grip, Vector3d::Zero(), {0.017, 0.017, 0.055}, {0.46f, 0.49f, 0.54f, 1.0f}));
        Isometry3d ring = hand.aim;
        ring.translation() = SceneHands::palm(hand);
        room.props.push_back(prop(*m_ring, ring, Vector3d::Zero(), {0.036, 0.036, 0.036}, color));
        const std::optional<Vector3d> on_menu = m_tools ? m_tools->panel.target(i) : std::nullopt;
        if (const std::optional<Vector3d> target = on_menu ? on_menu : look.target)
        {
            const Vector3d from = hand.aim.translation();
            const double length = std::max((*target - from).norm(), 1e-6);
            Isometry3d along = Isometry3d::Identity();
            along.linear() =
                Quaterniond::FromTwoVectors(-Vector3d::UnitZ(), (*target - from) / length).toRotationMatrix();
            along.translation() = from;
            MarkItem ray;
            ray.vertices = &m_ray;
            ray.count = 2;
            ray.edges = ray.smooth = true;
            const bool active =
                look.activity == SceneHands::Activity::Armed || look.activity == SceneHands::Activity::Holding;
            ray.color = active && !on_menu ? color : line_color(view.settings, 0.5f);
            ray.size = 2.0f;
            ray.model = place.model_of(along);
            ray.model.col(2) *= static_cast<float>(length);
            room.pointers.push_back(ray);
            if (!on_menu)
            {
                dot(*target, 0.004, color);
            }
        }
    }
    if (const auto& zoom = m_hands.zoom()) // what stays where it is
    {
        dot(zoom->pivot, 0.006, {1.0f, 0.70f, 0.15f, 1.0f});
    }
}

// For everybody else: a figure with a headset on.
void HeadsetMode::add_person(std::vector<DrawItem>& props) const
{
    const std::array<float, 4> body{0.42f, 0.56f, 0.72f, 1.0f}, skin{0.80f, 0.82f, 0.85f, 1.0f},
        white{0.95f, 0.95f, 0.96f, 1.0f}, black{0.05f, 0.05f, 0.06f, 1.0f};
    props.push_back(prop(*m_ball, m_frame.head, {0.0, 0.0, 0.10}, {0.078, 0.115, 0.098}, skin));
    props.push_back(prop(*m_box, m_frame.head, {0.0, 0.0, -0.005}, {0.17, 0.095, 0.075}, white));
    props.push_back(prop(*m_box, m_frame.head, {0.0, 0.0, -0.044}, {0.15, 0.075, 0.004}, black));
    Isometry3d chest = Isometry3d::Identity(); // upright below the head
    chest.linear() = headset::heading(m_frame.head).toRotationMatrix();
    chest.translation() = m_frame.head * Vector3d(0.0, 0.0, 0.10);
    props.push_back(prop(*m_ball, chest, {0.0, -0.42, 0.02}, {0.19, 0.27, 0.12}, body));
}

RoomItems HeadsetMode::add_room(const View& view, std::vector<MarkItem>& marks) const
{
    RoomItems room;
    if (worn())
    {
        add_floor(view, marks);
        add_hands(view, room);
        m_tools->add(m_hands.placement(), m_frame.head, m_frame.hands, shows_labels(view), room, marks);
        if (!view.camera.head)
        {
            add_person(room.props);
        }
    }
    return room;
}

bool HeadsetMode::shows_labels(const View& view) const
{
    return worn() && view.camera.head.has_value();
}

// =============================================================================
// The window
// =============================================================================

// Where somebody beside the person sees them and the scene.
void HeadsetMode::frame_person(Camera& camera) const
{
    const Placement& place = m_hands.placement();
    const Vector3d person = m_frame.head.translation() - Vector3d(0.0, 0.35, 0.0);
    const Vector3d scene = place.to_room(m_bounds.first.cast<double>());
    const double person_radius = 0.75, scene_radius = m_bounds.second * place.scale;
    Vector3d center = person;
    double radius = 1.6;
    if (scene_radius < 1.5) // both; larger, it is all around them
    {
        const Vector3d to_scene = scene - person;
        const double apart = to_scene.norm();
        radius = std::clamp(0.5 * (apart + person_radius + scene_radius), person_radius, 4.0);
        center += to_scene * std::clamp((radius - person_radius) / std::max(apart, 1e-6), 0.0, 1.0);
    }
    const Vector3d direction = headset::heading(m_frame.head) * Vector3d(-0.85, -0.3, -0.4);
    const Quaterniond to_scene = place.rotation.conjugate();
    camera.look_along((to_scene * direction).cast<float>(), (to_scene * Vector3d::UnitY()).cast<float>(),
                      /*animate=*/false);
    camera.frame(place.to_scene(center).cast<float>(), static_cast<float>(radius / place.scale), /*animate=*/false);
}

void HeadsetMode::update_cameras(float dt, const std::vector<View*>& views)
{
    const bool visible = worn();
    const Placement& place = m_hands.placement();
    for (View* view : views)
    {
        view->camera.head.reset();
        view->camera.also_visible.reset();
        if (visible)
        {
            const Vector3d person = m_frame.head.translation() - Vector3d(0.0, 0.6, 0.0);
            view->camera.also_visible = {place.to_scene(person).cast<float>(), static_cast<float>(1.5 / place.scale)};
        }
    }
    if (views.empty())
    {
        return;
    }
    Camera& camera = views.front()->camera;
    const bool spectator = visible && settings.monitor == MonitorView::Scene;
    if (m_spectator && (!spectator || m_spectator_view != views.front()))
    {
        // back to where the camera was
        const auto it = std::find(views.begin(), views.end(), m_spectator_view);
        if (it != views.end() && m_camera_before)
        {
            (*it)->camera.target = m_camera_before->target;
            (*it)->camera.distance = m_camera_before->distance;
            (*it)->camera.orientation = m_camera_before->orientation;
        }
        m_spectator.reset();
    }
    if (spectator)
    {
        if (!m_spectator)
        {
            m_camera_before = camera;
            m_spectator_view = views.front();
            frame_person(camera);
        }
        else if (!same(*m_spectator, place)) // it stays where it is in the room
        {
            const Placement& was = *m_spectator;
            camera.target = place.to_scene(was.to_room(camera.target.cast<double>())).cast<float>();
            camera.distance = static_cast<float>(double(camera.distance) * was.scale / place.scale);
            camera.orientation = (place.rotation.conjugate() * was.rotation * camera.orientation.cast<double>())
                                     .normalized()
                                     .cast<float>();
        }
        m_spectator = place;
    }
    if (visible && (settings.monitor == MonitorView::RightEye || settings.monitor == MonitorView::LeftEye))
    {
        const Isometry3d& eye = m_frame.eyes[settings.monitor == MonitorView::LeftEye ? 0 : 1].pose;
        const bool jump = !m_steady_eye || (m_steady_eye->translation() - eye.translation()).norm() > 0.5;
        m_steady_eye = jump || !settings.steady ? eye : mix(*m_steady_eye, eye, 1.0 - std::exp(-double(dt) / 0.12));
        camera.head = headset::head_view(*m_steady_eye, place, clip(m_steady_eye->translation()));
        camera.head->fov_y = settings.field_of_view * std::numbers::pi_v<float> / 180.0f;
    }
    else
    {
        m_steady_eye.reset();
    }
}

bool HeadsetMode::shows_pictures() const
{
    return worn() && m_drawn && settings.monitor == MonitorView::BothEyes;
}

std::array<ImTextureID, 2> HeadsetMode::pictures() const
{
    return shows_pictures() ? std::array{m_eyes[0]->texture_id(), m_eyes[1]->texture_id()}
                            : std::array<ImTextureID, 2>{};
}

float HeadsetMode::picture_aspect() const
{
    const Eigen::Vector2f half = m_frame.eyes[0].half; // the headset's pixels need not be square
    return half.x() > 0.0f && half.y() > 0.0f ? half.x() / half.y() : 1.0f;
}

HeadsetStatus HeadsetMode::status() const
{
    HeadsetStatus s;
    s.enabled = m_wanted;
    s.connected = m_session != nullptr;
    s.worn = worn();
    s.problem = m_problem;
    if (!m_session)
    {
        return s;
    }
    s.info = m_session->info();
    s.pictures_per_second = m_seconds_per_frame > 0.0 ? 1.0 / m_seconds_per_frame : 0.0;
    s.gpu_ms = m_eyes[0]->gpu_timer().total_ms() + m_eyes[1]->gpu_timer().total_ms();
    s.late = m_late;
    s.head_height = m_frame.head.translation().y();
    s.meters_per_unit = m_hands.placement().scale;
    s.scene_size = 2.0 * m_bounds.second * m_hands.placement().scale;
    for (size_t i = 0; i < 2; ++i)
    {
        s.hands[i] = m_hands.looks()[i].activity;
        s.hands_tracked[i] = m_frame.hands[i].tracked;
    }
    s.moved_parts = m_hands.parts().size();
    return s;
}

std::string HeadsetMode::caption() const
{
    if (!m_wanted)
    {
        return {};
    }
    if (!m_session)
    {
        return "VR: waiting for a headset";
    }
    if (!worn())
    {
        return "VR: put the headset on";
    }
    if (settings.monitor == MonitorView::BothEyes)
    {
        return headset_figures(status());
    }
    return std::format("VR: {} (Shift+V)", monitor_view_name(settings.monitor));
}

void HeadsetMode::draw_ui(bool panels)
{
    if (!panels || !panel_open)
    {
        return;
    }
    if (m_focus_panel && ImGui::GetFrameCount() > 3) // (after the start's own focus, see focus_viewport_once())
    {
        m_focus_panel = false;
        ImGui::SetNextWindowFocus();
    }
    const HeadsetPanelActions actions = draw_headset_panel(settings, status(), &panel_open);
    if (actions.toggle)
    {
        set_enabled(!m_wanted);
    }
    m_resize = m_resize || actions.resolution;
    if (actions.place)
    {
        m_placed = false;
    }
    if (actions.return_parts)
    {
        m_hands.return_parts();
    }
}

bool HeadsetMode::settled() const
{
    return !m_wanted || (m_session ? m_frames >= 30 : !m_problem.empty());
}

void HeadsetMode::save_pictures(const std::filesystem::path& screenshot) const
{
    for (size_t i = 0; m_drawn && i < 2; ++i)
    {
        const Eigen::Vector2f size = m_eyes[i]->size();
        const uint32_t width = uint32_t(size.x()), height = uint32_t(size.y());
        Buffer pixels(m_ctx, VkDeviceSize(width) * height * 4, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                      VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
        m_ctx.immediate_submit([&](VkCommandBuffer cb) {
            const auto barrier = [&](VkImageLayout from, VkImageLayout to, VkAccessFlags src, VkAccessFlags dst) {
                VkImageMemoryBarrier b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
                b.oldLayout = from;
                b.newLayout = to;
                b.srcAccessMask = src;
                b.dstAccessMask = dst;
                b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                b.image = m_eyes[i]->image();
                b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, 0, 0,
                                     nullptr, 0, nullptr, 1, &b);
            };
            barrier(VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                    VK_ACCESS_MEMORY_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT);
            VkBufferImageCopy copy{};
            copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
            copy.imageExtent = {width, height, 1};
            vkCmdCopyImageToBuffer(cb, m_eyes[i]->image(), VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, pixels.handle(), 1,
                                   &copy);
            barrier(VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                    VK_ACCESS_TRANSFER_READ_BIT, VK_ACCESS_SHADER_READ_BIT);
        });
        std::vector<uint8_t> rgba(size_t(width) * height * 4);
        pixels.read(rgba.data(), rgba.size());
        for (size_t p = 3; p < rgba.size(); p += 4)
        {
            rgba[p] = 255;
        }
        std::filesystem::path path = screenshot;
        path.replace_filename(std::format("{}_{}_eye.png", screenshot.stem().string(), i == 0 ? "left" : "right"));
        if (write_png(path, width, height, rgba))
        {
            viewer_log.info("Screenshot saved: {}", path.string());
        }
    }
}

} // namespace mesh_tools::viewer

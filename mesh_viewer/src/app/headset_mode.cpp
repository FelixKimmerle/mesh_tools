#include "headset_mode.hpp"

#include "immersive/headset/scene_probe.hpp"
#include "render/png.hpp"
#include "viewer_log.hpp"
#include "vulkan/context.hpp"
#include "vulkan/image_frame.hpp"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <exception>
#include <format>
#include <utility>

namespace mesh_tools::viewer
{

using Eigen::Vector3d;
using headset::HeadsetConnection;
using headset::HeadsetSession;
using headset::MonitorView;
using headset::Placement;
using headset::SceneHands;

namespace
{
constexpr double hint_seconds = 25.0; // that they are shown in the beginning
}

HeadsetMode::HeadsetMode(const VulkanContext& ctx, Scene& scene, Selection& selection,
                         std::chrono::milliseconds retry_after)
    : m_ctx(ctx), m_scene(scene), m_selection(selection), m_connection(ctx, retry_after)
{
}

HeadsetMode::~HeadsetMode()
{
    release();
}

void HeadsetMode::set_enabled(bool enabled)
{
    if (enabled && !m_connection.wanted())
    {
        panel_open = m_focus_panel = true;
    }
    m_connection.set_wanted(enabled);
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
// Coming and going
// =============================================================================

bool HeadsetMode::running() const
{
    return m_connection.session() && m_connection.session()->running();
}

bool HeadsetMode::worn() const
{
    return m_connection.session() && m_seen && m_connection.state() != HeadsetSession::State::Idle;
}

bool HeadsetMode::update()
{
    const HeadsetSession::State before = m_connection.state();
    switch (m_connection.update(settings.resolution))
    {
    case HeadsetConnection::Change::None:
        return false;
    case HeadsetConnection::Change::Connected:
        try
        {
            prepare();
        }
        catch (const std::exception& e)
        {
            m_connection.failed(e);
            release();
        }
        break;
    case HeadsetConnection::Change::Disconnected:
        release();
        break;
    case HeadsetConnection::Change::State:
        if (before == HeadsetSession::State::Idle && m_hands.untouched())
        {
            m_placed = false; // put on (again), maybe somewhere else
            m_seconds = 0.0;
        }
        break;
    case HeadsetConnection::Change::Problem:
        break;
    }
    return true;
}

void HeadsetMode::prepare()
{
    if (!m_props)
    {
        m_props = std::make_unique<HeadsetProps>(m_ctx);
    }
    create_renderers();
    m_tools = std::make_unique<HeadsetTools>(m_ctx);
    m_resize = m_seen = m_placed = false;
    m_frames = m_late = 0;
    m_seconds_per_frame = m_seconds = m_tunnel = 0.0;
}

void HeadsetMode::release()
{
    m_ctx.wait_idle();
    if (m_frames > 30 && m_eyes[0])
    {
        viewer_log.info("VR: {} pictures, {:.0f} per second at the end, {} late, GPU {:.1f} ms", m_frames,
                        m_seconds_per_frame > 0.0 ? 1.0 / m_seconds_per_frame : 0.0, m_late,
                        m_eyes[0]->gpu_timer().total_ms() + m_eyes[1]->gpu_timer().total_ms());
    }
    m_eyes = {};
    m_tools.reset();
    m_drawn = m_seen = m_placed = false;
    m_hands.forget_parts_if([](ObjectId) { return true; });
    m_hands.forget_history();
}

void HeadsetMode::create_renderers()
{
    m_ctx.wait_idle();
    m_msaa = settings.msaa_samples;
    m_drawn = false;
    const headset::HeadsetInfo& info = m_connection.session()->info();
    for (auto& eye : m_eyes)
    {
        eye = std::make_unique<ViewportRenderer>(m_ctx, static_cast<VkSampleCountFlagBits>(m_msaa));
        eye->resize(info.eye_width, info.eye_height);
    }
}

void HeadsetMode::resize_pictures()
{
    m_connection.session()->set_resolution(settings.resolution);
    create_renderers();
    const headset::HeadsetInfo& info = m_connection.session()->info();
    viewer_log.info("VR: {}x{} per eye", info.eye_width, info.eye_height);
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
        const SceneObject* object = std::as_const(m_scene).find(id);
        return object ? std::pair{Vector3d(object->world_center().cast<double>()), double(object->world_radius())}
                      : std::pair{Vector3d(Vector3d::Zero()), 0.0};
    };
    return out;
}

// Where the person is, and whether the scene is still the same.
void HeadsetMode::see(const headset::HeadsetFrame& frame, const View& view)
{
    const std::pair<Eigen::Vector3f, float> before = m_bounds;
    m_bounds = m_scene.bounds_or_all(&view).value_or(std::pair{Eigen::Vector3f(Eigen::Vector3f::Zero()), 0.0f});
    if (m_bounds != before)
    {
        const float ratio = m_bounds.second / std::max(before.second, 1e-30f);
        const bool another_scene =
            ratio > 3.0f || ratio < 0.33f || (m_bounds.first - before.first).norm() > 3.0f * before.second;
        m_placed = m_placed && !another_scene && !m_hands.untouched();
        if (another_scene)
        {
            m_hands.forget_history();
        }
    }
    m_hands.forget_parts_if([this](ObjectId id) { return !m_scene.contains(id); });
    m_frame = frame;
    m_seen = true;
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
        if (!m_spectator.beside_person()) // (else the view's camera is not the user's)
        {
            m_facing = headset::upright_as_seen(view.camera.orientation);
        }
        m_hands.settings = settings.hands;
        m_hands.place(m_frame.head, m_facing, probe);
        m_placed = true;
    }
}

// What the hands do with the menu and the scene.
HeadsetMode::Wishes HeadsetMode::use_hands(View& view, const headset::SceneProbe& probe)
{
    m_hands.settings = settings.hands;
    m_tools->use_panel(m_frame.dt, m_frame.head, m_frame.hands, m_hands);
    for (size_t i = 0; i < 2; ++i)
    {
        m_frame.hands[i].busy = m_tools->panel.has(i);
    }
    SceneHands::Feedback feedback = m_hands.update(m_frame.dt, m_frame.head, m_frame.hands, probe);

    const HeadsetStatus now = status();
    const HeadsetMenuActions menu = m_tools->draw_menu(m_frame.dt,
                                                       {.settings = settings,
                                                        .status = now,
                                                        .view = view,
                                                        .colored = m_scene.colored_object(view, m_selection),
                                                        .time = transport(view),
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
    for (int i = 0; i < 2; ++i)
    {
        if (feedback.pulse[size_t(i)] > 0.0f)
        {
            m_connection.session()->vibrate(i, feedback.pulse[size_t(i)], 0.03f);
        }
    }
    return {feedback.click, menu.time_step};
}

Transport* HeadsetMode::transport(const View& view)
{
    SceneObject* const object = m_scene.time_object(view, m_selection);
    if (!object)
    {
        return nullptr;
    }
    Timeline& timeline = m_scene.timeline();
    return timeline.sync && timeline.num_steps() > 1 ? static_cast<Transport*>(&timeline) : &*object->time_series;
}

bool HeadsetMode::fulfill(const Wishes& wishes, const View& view)
{
    if (wishes.time_step)
    {
        if (transport(view) == &m_scene.timeline())
        {
            m_scene.set_timeline_step(*wishes.time_step);
        }
        else if (const SceneObject* object = m_scene.time_object(view, m_selection))
        {
            m_scene.set_time_step(object->id, *wishes.time_step);
        }
    }
    if (!wishes.click)
    {
        return false;
    }
    const Selection before = m_selection;
    const std::optional<headset::PartHit>& hit = wishes.click->hit;
    if (hit && view.settings.labels.any()) // the element at once: that is what gets labels
    {
        const SelectionItem item = SelectionItem::make_cell(hit->part, hit->block, hit->cell);
        m_selection.contains(item) ? m_selection.toggle(item) : m_selection.set(item);
    }
    else
    {
        apply_pick(m_selection, hit ? std::optional(PickHit{hit->part, hit->block, hit->cell}) : std::nullopt, {});
    }
    return m_selection != before;
}

// ID labels, and what stands beside the hands.
void HeadsetMode::write_texts(const View& view, const headset::SceneProbe& probe)
{
    HeadsetTools::Texts texts;
    const RenderSettings& look = view.settings;
    if (look.labels.any())
    {
        std::vector<LabelSource> sources = m_scene.label_sources(view);
        move_parts(sources);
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
        request.sources = sources;
        request.selection = m_selection.items;
        request.pointed = pointed;
        request.settings = &look.labels;
        request.shrink = 1.0f - look.explode_value();
        request.eye = place.to_scene(m_frame.head.translation());
        request.up = place.rotation.conjugate() * Vector3d::UnitY();
        request.text_angle *= double(look.labels.font_size / IdLabelSettings{}.font_size);
        texts.labels = compute_spatial_labels(request);
    }
    m_labels_waiting = texts.labels.waiting_for_topology;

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
            texts.cards[i] =
                control_hints(i, settings, {holds, m_hands.looks()[i].scene, object, m_frame.hands[i].up_down});
        }
        if (m_hands.zoom() && m_hands.zoom()->hands[i])
        {
            const double percent = 100.0 * m_hands.magnification(probe);
            texts.captions[i] = percent < 10.0 ? std::format("{:.1f} %", percent) : std::format("{:.0f} %", percent);
        }
    }
    m_tools->draw_texts(m_frame.dt, std::move(texts));
}

Tunnel HeadsetMode::tunnel(const View& view, size_t eye) const
{
    Tunnel out;
    out.strength = static_cast<float>(m_tunnel);
    out.radius = settings.comfort == headset::Comfort::Strong ? 0.42f : 0.75f;
    out.eye = m_frame.eyes[eye].pose.cast<float>();
    std::copy_n(view.settings.background.begin(), 3, out.background.begin());
    out.line = HeadsetProps::line_color(view.settings, 0.35f);
    return out;
}

HeadsetMode::Done HeadsetMode::frame(View& view)
{
    try
    {
        return running() ? draw_next(view) : Done{};
    }
    catch (const std::exception& e)
    {
        m_connection.failed(e);
        release();
        return {};
    }
}

HeadsetMode::Done HeadsetMode::draw_next(View& view)
{
    if (std::exchange(m_resize, false))
    {
        resize_pictures();
    }
    else if (m_msaa != settings.msaa_samples)
    {
        create_renderers();
    }
    HeadsetSession& session = *m_connection.session();
    const std::optional<headset::HeadsetFrame> f = session.begin_frame();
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

    ViewDrawLists lists = m_scene.draw_lists(view, m_selection);
    Wishes wishes;
    if (f->valid)
    {
        see(*f, view);
        const headset::SceneProbe finder = probe(view, lists);
        place_scene(view, finder);
        wishes = use_hands(view, finder);
        m_seconds += m_frame.dt;
        write_texts(view, finder);
        // The view narrows quickly, and opens again a bit slower.
        const double wanted = settings.comfort == headset::Comfort::Off ? 0.0 : m_hands.motion();
        m_tunnel += (1.0 - std::exp(-m_frame.dt / (wanted > m_tunnel ? 0.12 : 0.3))) * (wanted - m_tunnel);
        m_tunnel = m_tunnel < 0.01 && wanted == 0.0 ? 0.0 : m_tunnel;
    }

    move_parts(lists);
    const Placement& place = m_hands.placement();
    RoomItems room;
    if (m_seen)
    {
        if (settings.floor)
        {
            m_props->add_floor(place, view.settings, lists.marks);
        }
        m_props->add_hands(m_hands, m_frame, m_tools->panel, view.settings, room);
        m_tools->add(place, m_frame.head, m_frame.hands, /*labels=*/true, room, lists.marks);
    }
    const std::array<VkImage, 2> images{m_eyes[0]->image(), m_eyes[1]->image()};
    session.end_frame(*f, images, [&](VkCommandBuffer cb) {
        m_tools->record(cb);
        for (size_t i = 0; i < 2; ++i)
        {
            const headset::EyeView& eye = f->eyes[i];
            const headset::ClipRange clip =
                headset::clip_range(place, eye.pose.translation(), m_bounds.first.cast<double>(), m_bounds.second);
            room.tunnel = tunnel(view, i);
            m_eyes[i]->record(cb, headset::eye_frustum(eye, place, clip), lists.items, lists.glyphs, lists.highlight,
                              view.settings, lists.marks, room);
        }
        m_drawn = true;
    });
    Done done;
    done.draw_window = !f->draw || m_frames % uint64_t(std::max(settings.monitor_interval, 1)) == 0;
    done.selected = fulfill(wishes, view);
    return done;
}

// =============================================================================
// The window
// =============================================================================

RoomItems HeadsetMode::add_room(const View& view, std::vector<MarkItem>& marks) const
{
    RoomItems room;
    if (worn())
    {
        const Placement& place = m_hands.placement();
        if (settings.floor)
        {
            m_props->add_floor(place, view.settings, marks);
        }
        m_props->add_hands(m_hands, m_frame, m_tools->panel, view.settings, room);
        m_tools->add(place, m_frame.head, m_frame.hands, shows_labels(view), room, marks);
        if (!view.camera.head)
        {
            m_props->add_person(place, m_frame.head, room.props);
        }
    }
    return room;
}

bool HeadsetMode::shows_labels(const View& view) const
{
    return worn() && view.camera.head.has_value();
}

void HeadsetMode::update_cameras(float dt, const std::vector<View*>& views)
{
    std::optional<HeadsetSpectator::Room> room;
    if (worn())
    {
        room.emplace(m_frame, m_hands.placement(), m_bounds);
    }
    m_spectator.update(dt, settings, room, views);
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
    s.enabled = enabled();
    s.connected = m_connection.session() != nullptr;
    s.worn = worn();
    s.problem = m_connection.problem();
    if (!s.connected)
    {
        return s;
    }
    s.info = m_connection.session()->info();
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
    if (!enabled())
    {
        return {};
    }
    if (!m_connection.session())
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
        set_enabled(!enabled());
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
    return !enabled() || (m_connection.session() ? m_frames >= 30 : !m_connection.problem().empty());
}

void HeadsetMode::save_pictures(const std::filesystem::path& screenshot) const
{
    for (size_t i = 0; m_drawn && i < 2; ++i)
    {
        RgbaImage image = read_image(m_ctx, m_eyes[i]->image(), uint32_t(m_eyes[i]->size().x()),
                                     uint32_t(m_eyes[i]->size().y()), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
        for (size_t p = 3; p < image.rgba.size(); p += 4)
        {
            image.rgba[p] = 255;
        }
        std::filesystem::path path = screenshot;
        path.replace_filename(std::format("{}_{}_eye.png", screenshot.stem().string(), i == 0 ? "left" : "right"));
        if (write_png(path, image.width, image.height, image.rgba))
        {
            viewer_log.info("Screenshot saved: {}", path.string());
        }
    }
}

} // namespace mesh_tools::viewer

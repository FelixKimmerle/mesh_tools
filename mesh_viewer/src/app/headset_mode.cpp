#include "headset_mode.hpp"

#include "immersive/headset/scene_probe.hpp"
#include "render/png.hpp"
#include "viewer_log.hpp"
#include "vulkan/context.hpp"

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
// Where the light comes from, for somebody the scene is put in front of: from above, over their left shoulder.
const Vector3d over_the_shoulder(-0.4, 1.0, 0.6);
// Transparent surfaces keep their order while the head moves less than this (meters): nobody holds it still.
constexpr double still = 0.003;

constexpr float most_pixels = 1.5f; // the largest resolution, like the slider's
constexpr int slider_rests = 8;     // pictures, until it is worth to make other images

// Of a picture, along one side of the headset's that is so long.
uint32_t pixels(uint32_t side, float resolution)
{
    const uint32_t wanted = uint32_t(std::lround(double(side) * resolution / 8.0)) * 8u;
    return resolution == 1.0f ? side : resolution < 1.0f ? std::clamp(wanted, 1u, side) : std::max(wanted, side);
}

EyeQuality eye_quality(const headset::HeadsetSettings& settings)
{
    EyeQuality q{.samples = settings.msaa_samples, .over_time = settings.calm_lines == headset::CalmLines::OverTime};
    // WiVRn sends all pixels up to 14 degrees around resting_gaze(), half as many in each direction from there to 26
    // degrees, and a third to a sixth outside. With 0.5, the middle is half faded there.
    const float saving = settings.outer_saving;
    if (saving > 0.0f)
    {
        q.middle =
            saving < 0.5f ? std::lerp(0.75f, 0.45f, 2.0f * saving) : std::lerp(0.45f, 0.34f, 2.0f * saving - 1.0f);
        q.outer_scale = saving < 0.5f ? 1.0f : std::lerp(1.0f, 0.5f, 2.0f * saving - 1.0f);
        if (q.outer_scale == 1.0f && q.samples == 1 && !q.over_time) // (else all is the same)
        {
            q.middle = 1.0f;
        }
    }
    return q;
}
} // namespace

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
        static_cast<MonitorView>((static_cast<int>(settings.monitor) + 1) % (static_cast<int>(MonitorView::Off) + 1));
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
    switch (m_connection.update())
    {
    case HeadsetConnection::Change::None:
        return false;
    case HeadsetConnection::Change::Connected:
        try
        {
            m_image_resolution = image_resolution();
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
            m_hints.reset();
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
    m_frames = 0;
    m_pace = {};
    m_times.clear();
    m_work.reset();
    // WiVRn (Monado), and SteamVR
    m_runtime_load =
        std::make_unique<GpuLoadOfOthers>(std::vector<std::string>{"wivrn-server", "monado-service", "vrcompositor"});
    m_seconds_per_frame = m_seconds = m_tunnel = 0.0;
    m_hints.reset();
}

void HeadsetMode::release()
{
    m_ctx.wait_idle();
    if (m_frames > 30 && m_eyes[0])
    {
        viewer_log.info("VR: {} pictures, {:.0f} per second at the end, {} late in the last {:.0f} s, GPU {:.1f} ms",
                        m_frames, m_seconds_per_frame > 0.0 ? 1.0 / m_seconds_per_frame : 0.0, m_times.late(),
                        headset::PictureTimes::seconds, gpu_ms());
    }
    m_eyes = {};
    m_menu_eyes = {};
    m_menu_drawn = false;
    m_menu_pixels.setZero();
    m_order.reset();
    m_tools.reset();
    m_runtime_load.reset();
    m_work.reset();
    m_drawn = m_seen = m_placed = false;
    m_hands.forget_parts_if([](ObjectId) { return true; });
    m_beside.clear();
}

void HeadsetMode::create_renderers()
{
    m_ctx.wait_idle();
    m_quality = eye_quality(settings);
    m_drawn = m_menu_drawn = false;
    m_menu_eyes = {}; // (they know the headset's images)
    const headset::HeadsetInfo& info = m_connection.session()->info();
    for (auto& eye : m_eyes)
    {
        eye = std::make_unique<EyePicture>(m_ctx, m_quality, HeadsetSession::format);
        eye->resize({pixels(info.eye_width, m_image_resolution), pixels(info.eye_height, m_image_resolution)},
                    {info.eye_width, info.eye_height});
    }
    m_order = std::make_unique<SurfaceOrder>(m_ctx);
    m_pace.restart();
}

// (no smaller images for a lower resolution: only a part of them is drawn, so that it can change at any time)
float HeadsetMode::image_resolution() const
{
    // (the automatic would want larger ones again and again)
    return settings.resolution <= 1.0f ? 1.0f : settings.auto_resolution ? most_pixels : settings.resolution;
}

bool HeadsetMode::outer_saving_moves()
{
    m_outer_saving = {settings.outer_saving,
                      settings.outer_saving == m_outer_saving.first ? m_outer_saving.second + 1 : 0};
    return m_outer_saving.second < slider_rests && m_drawn;
}

// =============================================================================
// The headset's pictures
// =============================================================================

void HeadsetMode::set_beside(ViewDrawLists& lists) const
{
    const auto set = [&](auto& items) {
        for (auto& item : items)
        {
            if (const auto it = m_beside.find(item.object); it != m_beside.end())
            {
                item.model.template topRightCorner<3, 1>() += it->second;
            }
        }
    };
    if (!m_beside.empty())
    {
        set(lists.items);
        set(lists.glyphs);
        set(lists.highlight);
        set(lists.marks);
    }
}

void HeadsetMode::move_by_hand(ViewDrawLists& lists) const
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
                item.model = it->second.matrix() * item.model;
            }
        }
    };
    move(lists.items);
    for (DrawItem& item : lists.items)
    {
        const auto now = parts.find(item.object);
        const auto before = m_parts_before.find(item.object);
        item.moves = now != parts.end() &&
                     (before == m_parts_before.end() || !before->second.matrix().isApprox(now->second.matrix(), 1e-7));
    }
    move(lists.glyphs);
    move(lists.highlight);
    move(lists.marks);
}

void HeadsetMode::move_parts(ViewDrawLists& lists) const
{
    set_beside(lists);
    move_by_hand(lists);
}

void HeadsetMode::move_parts(std::vector<LabelSource>& sources) const
{
    for (LabelSource& source : sources)
    {
        const auto beside = m_beside.find(source.object);
        const auto part = m_hands.parts().find(source.object);
        if (beside == m_beside.end() && part == m_hands.parts().end())
        {
            continue;
        }
        Eigen::Matrix4d model = source.model.cast<double>();
        model.topRightCorner<3, 1>() += beside == m_beside.end() ? Vector3d(Vector3d::Zero()) : beside->second;
        source.model = (part == m_hands.parts().end() ? model : part->second.matrix() * model).cast<float>();
    }
}

std::pair<Vector3d, double> HeadsetMode::stand(const SceneObject& object) const
{
    const auto it = m_beside.find(object.id);
    const Vector3d own = object.world_center().cast<double>();
    return {it == m_beside.end() ? own : Vector3d(own + it->second), double(object.world_radius())};
}

// Meshes from different files need not have anything to do with each other: at their own places they could be so far
// apart that one sees only one of them, or two dots. Then a new one stands to the right of the others, as the viewer
// sees it.
void HeadsetMode::find_place(const std::vector<ObjectId>& known, const View& view)
{
    std::vector<std::pair<Eigen::Vector3f, float>> others;
    const auto shown = [&](const SceneObject& object) {
        return view.shows(object.id, object.visible) && object.info.bounds.valid();
    };
    const auto is_known = [&](ObjectId id) { return std::find(known.begin(), known.end(), id) != known.end(); };
    for (const auto& object : m_scene.objects())
    {
        if (is_known(object->id) && shown(*object))
        {
            const auto [center, radius] = stand(*object);
            others.emplace_back(center.cast<float>(), float(radius));
        }
    }
    for (const auto& object : m_scene.objects())
    {
        if (is_known(object->id))
        {
            continue;
        }
        if (const FilterNode* producer = m_scene.find_filter(object->producer)) // it takes the place of its input
        {
            const auto input = producer->inputs.empty() ? m_beside.end() : m_beside.find(producer->inputs[0]);
            if (input != m_beside.end())
            {
                m_beside[object->id] = Vector3d(input->second);
            }
            continue;
        }
        const auto all = Scene::around(others);
        if (!shown(*object) || !all)
        {
            continue;
        }
        const auto [own, radius] = stand(*object);
        const Vector3d center = all->first.cast<double>();
        const double size = double(all->second);
        if ((own - center).norm() > SceneHands::together * (radius + size))
        {
            const Vector3d right = m_hands.placement().rotation.conjugate() *
                                   (headset::heading(m_frame.head) * Vector3d(Vector3d::UnitX()));
            m_beside[object->id] = center + (size + radius + 0.2 * std::min(size, radius)) * right - own;
            viewer_log.info("VR: {} lies far away from the other meshes, and is shown beside them", object->name);
        }
        const auto [center_now, radius_now] = stand(*object);
        others.emplace_back(center_now.cast<float>(), float(radius_now));
    }
}

// `lists`: with all parts in their places.
headset::SceneProbe HeadsetMode::probe(const View& view, const ViewDrawLists& lists) const
{
    headset::SceneProbe out = headset::make_probe(lists.items, m_hands.parts(), 1.0f - view.settings.explode_value(),
                                                  m_bounds.first.cast<double>(), double(m_bounds.second));
    for (const auto& object : m_scene.objects())
    {
        if (view.shows(object->id, object->visible) && object->info.bounds.valid())
        {
            const auto [center, radius] = stand(*object);
            out.parts.push_back({object->id, center, radius});
        }
    }
    return out;
}

// Of the scene as it is drawn: meshes that were taken out may be far away.
std::pair<Eigen::Vector3f, float> HeadsetMode::drawn_bounds() const
{
    std::pair<Eigen::Vector3f, float> out = m_bounds;
    for (const auto& [id, pose] : m_hands.parts())
    {
        if (const SceneObject* object = std::as_const(m_scene).find(id))
        {
            const auto [center, radius] = stand(*object);
            const double off = (pose * center - m_bounds.first.cast<double>()).norm();
            out.second = std::max(out.second, float(off + radius));
        }
    }
    return out;
}

// Where the person is, and whether the scene is still the same.
void HeadsetMode::see(const headset::HeadsetFrame& frame, const View& view)
{
    const std::pair<Eigen::Vector3f, float> before = m_bounds;
    const bool replaced = !m_objects.empty() && std::none_of(m_objects.begin(), m_objects.end(),
                                                             [this](ObjectId id) { return m_scene.contains(id); });
    std::erase_if(m_beside, [this](const auto& b) { return !m_scene.contains(b.first); });
    if (m_placed && !m_objects.empty() && !replaced)
    {
        find_place(m_objects, view);
    }
    m_objects.clear();
    std::vector<std::pair<Eigen::Vector3f, float>> spheres;
    for (const auto& object : m_scene.objects())
    {
        m_objects.push_back(object->id);
        if (view.shows(object->id, object->visible) && object->info.bounds.valid())
        {
            const auto [center, radius] = stand(*object);
            spheres.emplace_back(center.cast<float>(), float(radius));
        }
    }
    const auto shown = spheres.empty() ? m_scene.bounds() : Scene::around(spheres);
    m_bounds = shown.value_or(std::pair{Eigen::Vector3f(Eigen::Vector3f::Zero()), 0.0f});
    if (m_bounds != before || replaced)
    {
        const float ratio = m_bounds.second / std::max(before.second, 1e-30f);
        const bool another_scene =
            replaced || ratio > 3.0f || ratio < 0.33f || (m_bounds.first - before.first).norm() > 3.0f * before.second;
        m_placed = m_placed && !another_scene && !m_hands.untouched();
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
        m_light = headset::heading(m_frame.head) * over_the_shoulder.normalized();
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

    if (feedback.stick_click)
    {
        view.settings.explode.toggle();
    }
    if (feedback.flying_stick_click)
    {
        m_hints = !shows_hints();
    }
    const HeadsetStatus now = status();
    SceneObject* const mesh = m_scene.colored_object(view, m_selection);
    const ObjectId mesh_id = mesh ? mesh->id : 0;
    const HeadsetMenuActions menu = m_tools->draw_menu(m_frame.dt,
                                                       {.settings = settings,
                                                        .status = now,
                                                        .view = view,
                                                        .scene = m_scene,
                                                        .folder = m_folder,
                                                        .colored = mesh,
                                                        .arrows = arrows_on(m_scene, mesh_id),
                                                        .time = transport(view),
                                                        .labels_waiting = m_labels_waiting,
                                                        .window_in_stereo = window_in_stereo},
                                                       feedback.pulse);
    if (menu.place)
    {
        m_hands.bring_back(m_frame.head, probe);
    }
    if (std::exchange(m_go_inside, false) || menu.go_inside)
    {
        m_hands.go_inside(m_frame.head, probe);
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
    return {feedback.click, menu, mesh_id};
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
    const HeadsetMenuActions& menu = wishes.menu;
    if (menu.time_step)
    {
        if (transport(view) == &m_scene.timeline())
        {
            m_scene.set_timeline_step(*menu.time_step);
        }
        else if (const SceneObject* object = m_scene.time_object(view, m_selection))
        {
            m_scene.set_time_step(object->id, *menu.time_step);
        }
    }
    const Selection before = m_selection;
    const auto forget = [this](ObjectId id) { // and what is made from it
        for (const ObjectId gone : m_scene.dependents(id))
        {
            m_selection.remove_object(gone);
        }
    };
    if (menu.arrows && m_scene.find(wishes.mesh))
    {
        if (const ObjectId filter = arrows_on(m_scene, wishes.mesh).filter; filter && menu.arrows->field.empty())
        {
            forget(filter);
        }
        set_arrows(m_scene, wishes.mesh, *menu.arrows);
    }
    if (menu.remove && m_scene.find(*menu.remove))
    {
        forget(*menu.remove);
        m_scene.remove(*menu.remove);
    }
    if (menu.select && m_scene.find(*menu.select))
    {
        m_selection.set(SelectionItem::make_object(*menu.select));
    }
    if (!wishes.click)
    {
        return m_selection != before;
    }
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

    if (std::exchange(m_hints_setting, settings.hints) != settings.hints)
    {
        m_hints.reset();
    }
    // They are in the pictures of the eyes, so with a low resolution they get larger, or nobody could read them. In
    // steps: the automatic resolution always moves a bit.
    const double size = std::clamp(0.9 / double(settings.resolution), 1.0, 2.0);
    if (size == 1.0 || std::abs(std::log(size / m_card_size)) > 0.12)
    {
        m_card_size = size;
    }
    texts.card_size = m_card_size;
    const bool hints = shows_hints();
    const bool holds = std::any_of(m_hands.looks().begin(), m_hands.looks().end(),
                                   [](const SceneHands::Look& look) { return look.scene; });
    for (size_t i = 0; i < 2; ++i)
    {
        if (hints)
        {
            const headset::HandState& hand = m_frame.hands[i];
            const bool object = m_hands.turned_by(hand, m_frame.head, probe).has_value();
            texts.cards[i] =
                control_hints(i, settings, {holds, m_hands.looks()[i].scene, object, hand.up_down, hand.stick_presses});
        }
        if (m_hands.zoom() && m_hands.zoom()->hands[i])
        {
            const double percent = 100.0 * m_hands.magnification(probe);
            texts.captions[i] = percent < 10.0 ? std::format("{:.1f} %", percent) : std::format("{:.0f} %", percent);
        }
    }
    m_tools->draw_texts(m_frame.dt, std::move(texts));
}

bool HeadsetMode::shows_hints() const
{
    return m_hints.value_or(settings.hints == headset::Hints::Always ||
                            (settings.hints == headset::Hints::AtFirst && m_seconds < hint_seconds));
}

Eigen::Vector3f HeadsetMode::light() const
{
    return (m_hands.placement().rotation.conjugate() * m_light).cast<float>();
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

HeadsetMode::Done HeadsetMode::frame(View& view, double window_gpu_ms)
{
    try
    {
        if (shows_pictures())
        {
            window_gpu_ms += m_eyes[0]->copy_ms() + m_eyes[1]->copy_ms();
        }
        return running() ? draw_next(view, window_gpu_ms) : Done{};
    }
    catch (const std::exception& e)
    {
        m_connection.failed(e);
        release();
        return {};
    }
}

void HeadsetMode::choose_size()
{
    const headset::HeadsetInfo& info = m_connection.session()->info();
    const float resolution = std::min(settings.resolution, m_image_resolution);
    for (auto& eye : m_eyes)
    {
        eye->draw_part(pixels(info.eye_width, resolution), pixels(info.eye_height, resolution), resolution);
    }
}

// The menu has all pixels, whatever the resolution of the scene, and nothing that calms or saves. (Its edges and texts
// are smooth without more samples.)
std::optional<HeadsetSession::Inset> HeadsetMode::menu_pictures(const headset::HeadsetFrame& frame, const View& view,
                                                                const RoomItems& room)
{
    const auto menu = m_seen && frame.valid ? m_tools->menu_alone(room) : std::nullopt;
    if (!menu)
    {
        return std::nullopt;
    }
    const headset::HeadsetInfo& info = m_connection.session()->info();
    const auto seen = headset::panel_view(m_tools->panel.pose(), m_tools->panel.size(), frame.eyes,
                                          {int(info.eye_width), int(info.eye_height)}, m_menu_pixels);
    if (!seen)
    {
        return std::nullopt;
    }
    m_menu_pixels = seen->pixels;
    if (!m_menu_eyes[0])
    {
        for (auto& eye : m_menu_eyes)
        {
            eye = std::make_unique<EyePicture>(m_ctx, EyeQuality{.samples = 1}, HeadsetSession::format);
            eye->resize(info.eye_width, info.eye_height);
        }
    }
    RenderSettings look = view.settings;
    look.background[3] = 0.0f;
    look.show_surface = look.show_edges = look.show_nodes = false;
    const auto record = [this, items = *menu, view = *seen, look, bounds = drawn_bounds()](VkCommandBuffer cb,
                                                                                           const auto& targets) {
        const Placement& place = m_hands.placement();
        for (size_t i = 0; i < 2; ++i)
        {
            const headset::EyeView& eye = view.eyes[i];
            const headset::ClipRange clip =
                headset::clip_range(place, eye.pose.translation(), bounds.first.cast<double>(), bounds.second);
            EyePicture& picture = *m_menu_eyes[i];
            picture.draw_part(uint32_t(view.pixels.x()), uint32_t(view.pixels.y()), view.pixel_scale);
            picture.set_outline(view.outline);
            picture.record(cb, targets[i], headset::eye_frustum(eye, place, clip), {}, {}, {}, look, {}, items);
        }
    };
    return HeadsetSession::Inset{*seen, record};
}

HeadsetMode::Done HeadsetMode::draw_next(View& view, double window_gpu_ms)
{
    const bool moves = outer_saving_moves();
    if ((std::exchange(m_resize, false) && m_image_resolution != image_resolution()) ||
        (settings.auto_resolution && settings.resolution > m_image_resolution))
    {
        m_image_resolution = image_resolution();
        create_renderers();
    }
    else if (m_quality != eye_quality(settings) && !moves)
    {
        create_renderers();
    }
    HeadsetSession& session = *m_connection.session();
    finish_work();
    session.set_rate(settings.picture_rate);
    const std::optional<headset::HeadsetFrame> f = session.begin_frame();
    const auto start = std::chrono::steady_clock::now();
    if (!f)
    {
        return {};
    }
    ++m_frames;
    if (f->dt > 0.0)
    {
        m_seconds_per_frame += (m_frames < 10 ? 0.5 : 0.03) * (f->dt - m_seconds_per_frame);
    }

    ViewDrawLists lists = m_scene.draw_lists(view, m_selection);
    if (f->valid)
    {
        see(*f, view);
    }
    set_beside(lists);
    Wishes wishes;
    if (f->valid)
    {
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

    move_by_hand(lists);
    const Placement& place = m_hands.placement();
    RoomItems room;
    if (m_seen)
    {
        room.light = light();
        if (settings.floor)
        {
            m_props->add_floor(place, m_frame.head, view.settings, lists.marks);
        }
        m_props->add_hands(m_hands, m_frame, m_tools->panel, view.settings, room);
        m_tools->add(place, m_frame.head, m_frame.hands, /*labels=*/true, room, lists.marks);
    }
    choose_size();
    Done done;
    const int interval = m_pace.window_interval(settings.monitor_interval);
    done.draw_window = !f->draw || m_frames % uint64_t(interval) == 0;
    bool drawn = false;
    const Vector3d between = place.to_scene(0.5 * (f->eyes[0].pose.translation() + f->eyes[1].pose.translation()));
    room.between_eyes = between.cast<float>();
    const std::optional<HeadsetSession::Inset> menu = menu_pictures(*f, view, room);
    if (menu && settings.monitor != MonitorView::BothEyes)
    {
        room.pictures.pop_back(); // (the window has only the pictures below it)
    }
    const std::pair<Eigen::Vector3f, float> bounds = drawn_bounds();
    const auto draw_eyes = [&](VkCommandBuffer cb, const auto& targets) {
        m_tools->record(cb);
        if (view.settings.show_surface && view.settings.surface_opacity < 1.0f)
        {
            // A picture never waits for the order: it takes the newest there is.
            m_order->update(lists.items, 1.0f - view.settings.explode_value(), *room.between_eyes,
                            /*max_wait_ms=*/0.0, float(still / place.scale));
            room.order = m_order.get();
        }
        for (size_t i = 0; i < 2; ++i)
        {
            const headset::EyeView& eye = f->eyes[i];
            const headset::ClipRange clip =
                headset::clip_range(place, eye.pose.translation(), bounds.first.cast<double>(), bounds.second);
            room.tunnel = tunnel(view, i);
            m_eyes[i]->look_at(headset::resting_gaze(eye, f->head));
            m_eyes[i]->set_calm(settings.calm_lines == headset::CalmLines::Off ? std::nullopt
                                                                               : std::optional(settings.sharpness));
            m_eyes[i]->record(cb, targets[i], headset::eye_frustum(eye, place, clip), lists.items, lists.glyphs,
                              lists.highlight, view.settings, lists.marks, room);
            if (settings.monitor == MonitorView::BothEyes && done.draw_window)
            {
                m_eyes[i]->record_copy(cb);
            }
        }
        m_drawn = drawn = true;
    };
    session.end_frame(*f, m_eyes[0]->handed_over(), draw_eyes, menu ? &*menu : nullptr);
    m_menu_drawn = drawn && menu;
    m_parts_before = m_hands.parts();
    if (drawn)
    {
        m_pace.set_budget(settings.gpu_budget, most_pixels);
        m_pace.set_others(m_runtime_load ? 1e-3 * m_runtime_load->load().drawing : 0.0);
        m_pace.add(gpu_ms(), 1e3 * f->period, f->late, window_gpu_ms);
        if (settings.auto_resolution)
        {
            settings.resolution = m_pace.next_resolution(settings.resolution);
        }
    }
    done.selected = fulfill(wishes, view);
    done.open = wishes.menu.open;
    done.add = wishes.menu.add;
    if (f->dt > 0.0 && m_frames > 30) // (the first ones are late by nature)
    {
        double gpu = 0.0;
        for (size_t i = 0; i < 2; ++i)
        {
            gpu += m_eyes[i]->last_gpu_ms() + (m_menu_drawn ? m_menu_eyes[i]->last_gpu_ms() : 0.0);
        }
        m_work = Work{{.interval_ms = 1e3 * f->dt,
                       .period_ms = 1e3 * f->period,
                       .gpu_ms = gpu,
                       .window_gpu_ms = done.draw_window ? window_gpu_ms : 0.0,
                       .late = f->late},
                      start,
                      drawn ? session.waited() : 0.0,
                      std::chrono::steady_clock::now(),
                      done.draw_window};
    }
    return done;
}

void HeadsetMode::finish_work()
{
    if (m_work)
    {
        const auto now = std::chrono::steady_clock::now();
        const std::chrono::duration<double, std::milli> window = now - m_work->window;
        const std::chrono::duration<double, std::milli> all = now - m_work->start;
        m_work->time.window_cpu_ms = m_work->with_window ? window.count() : 0.0;
        m_work->time.cpu_ms = std::max(0.0, all.count() - m_work->time.window_cpu_ms - 1e3 * m_work->waited);
        m_times.add(m_work->time);
        m_work.reset();
    }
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
            m_props->add_floor(place, m_frame.head, view.settings, marks);
        }
        m_props->add_hands(m_hands, m_frame, m_tools->panel, view.settings, room);
        m_tools->add(place, m_frame.head, m_frame.hands, shows_labels(view), room, marks);
        if (view.camera.head)
        {
            room.light = light();
        }
        else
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
        room.emplace(m_frame, m_hands.placement(), drawn_bounds());
    }
    m_spectator.update(dt, settings, room, views);
}

bool HeadsetMode::window_rests() const
{
    return worn() && settings.monitor == MonitorView::Off;
}

bool HeadsetMode::shows_pictures() const
{
    return worn() && settings.monitor == MonitorView::BothEyes && m_eyes[1]->copy();
}

std::array<ImTextureID, 2> HeadsetMode::pictures() const
{
    return shows_pictures() ? std::array{m_eyes[0]->copy(), m_eyes[1]->copy()} : std::array<ImTextureID, 2>{};
}

std::optional<StereoPicture::Pair> HeadsetMode::stereo_pair() const
{
    if (!shows_pictures())
    {
        return std::nullopt;
    }
    StereoPicture::Pair pair;
    pair.part = picture_part();
    const std::pair<Eigen::Vector3f, float> bounds = drawn_bounds();
    for (size_t i = 0; i < 2; ++i)
    {
        const headset::EyeView& eye = m_frame.eyes[i];
        const Placement& place = m_hands.placement();
        pair.images[i] = m_eyes[i]->copy_view();
        pair.numbers[i] = m_eyes[i]->copy_number();
        pair.eyes[i] = headset::eye_frustum(
            eye, place, headset::clip_range(place, eye.pose.translation(), bounds.first.cast<double>(), bounds.second));
    }
    return pair;
}

float HeadsetMode::picture_aspect() const
{
    const Eigen::Vector2f half = m_frame.eyes[0].half; // the headset's pixels need not be square
    return half.x() > 0.0f && half.y() > 0.0f ? half.x() / half.y() : 1.0f;
}

Eigen::Vector2f HeadsetMode::picture_part() const
{
    if (!shows_pictures())
    {
        return Eigen::Vector2f::Ones();
    }
    const headset::HeadsetInfo& info = m_connection.session()->info();
    const Eigen::Vector2f all{float(info.eye_width), float(info.eye_height)};
    const VkExtent2D filled = m_eyes[0]->handed_over();
    const Eigen::Vector2f part{float(filled.width), float(filled.height)};
    // (what is beside the part must not show at its edge)
    return ((part.array() < all.array()).select(part.array() - 0.5f, all.array()) / all.array()).matrix();
}

double HeadsetMode::gpu_ms() const
{
    const double menu = m_menu_drawn ? m_menu_eyes[0]->gpu_ms() + m_menu_eyes[1]->gpu_ms() : 0.0;
    return m_eyes[0]->gpu_ms() + m_eyes[1]->gpu_ms() + menu;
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
    s.gpu_ms = gpu_ms();
    s.picture_width = uint32_t(m_eyes[0]->size().x());
    s.picture_height = uint32_t(m_eyes[0]->size().y());
    s.times = &m_times;
    s.gpu_share = settings.auto_resolution ? m_pace.share() : 0.0;
    s.rate = m_connection.session()->rate();
    if (m_runtime_load && s.pictures_per_second > 0.0)
    {
        const GpuLoad load = m_runtime_load->load();
        s.runtime = {load.drawing / s.pictures_per_second, load.video / s.pictures_per_second};
    }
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

std::vector<std::pair<std::string, double>> HeadsetMode::gpu_sections() const
{
    std::vector<std::pair<std::string, double>> out;
    if (m_menu_drawn)
    {
        out.emplace_back("menu", m_menu_eyes[0]->gpu_ms() + m_menu_eyes[1]->gpu_ms());
    }
    for (const auto& eye : m_eyes)
    {
        for (const auto& [part, ms] : eye ? eye->gpu_sections() : std::vector<std::pair<std::string, double>>{})
        {
            const auto it = std::find_if(out.begin(), out.end(), [&](const auto& o) { return o.first == part; });
            it != out.end() ? void(it->second += ms) : void(out.emplace_back(part, ms));
        }
    }
    return out;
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
    if (settings.monitor == MonitorView::Off)
    {
        return "VR: only in the headset (Shift+V)";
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
        const RgbaImage image = m_eyes[i]->read();
        std::filesystem::path path = screenshot;
        path.replace_filename(std::format("{}_{}_eye.png", screenshot.stem().string(), i == 0 ? "left" : "right"));
        if (write_png(path, image.width, image.height, image.rgba))
        {
            viewer_log.info("Screenshot saved: {}", path.string());
        }
    }
}

} // namespace mesh_tools::viewer

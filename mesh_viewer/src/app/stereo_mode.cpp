#include "stereo_mode.hpp"

#include "picking/visible_depths.hpp"
#include "platform/window.hpp"
#include "viewer_log.hpp"
#include "vulkan/context.hpp"

#include <imgui.h>

#include <algorithm>
#include <numbers>
#include <utility>

namespace mesh_tools::viewer
{

using Eigen::Vector3f;

namespace
{

// What the view shows, or else where the scene is.
DepthRange depths(const Frustum& view, const Camera& camera, const StereoMode::Shown& shown)
{
    const auto sphere = [&](const Vector3f& center, float radius) {
        const float depth = (center - view.eye.cast<float>()).dot(view.forward());
        const float near = std::max(depth - radius, view.z_near);
        return DepthRange{near, std::max(depth + radius, near)};
    };
    const float shrink = 1.0f - shown.settings.explode_value();
    std::optional<DepthRange> range = visible_depths(view, shown.lists.items, shrink);
    if (camera.also_visible && !camera.head)
    {
        // (the person with the headset fills only the middle of it)
        const auto& [center, radius] = *camera.also_visible;
        const DepthRange person = sphere(center, 0.4f * radius);
        range = range ? DepthRange{std::min(range->near, person.near), std::max(range->far, person.far)} : person;
    }
    return range.value_or(sphere(camera.scene_center, camera.scene_radius));
}

StereoFigures figures(const stereo::EyePair& eyes, const Frustum& middle, const DepthRange& visible,
                      const StereoMode::Place& place)
{
    const float width = place.height * middle.half.x() / middle.half.y();
    return {.height = place.height,
            .nearest = width * eyes.parallax(visible.near, middle),
            .farthest = width * eyes.parallax(visible.far, middle)};
}

} // namespace

StereoMode::StereoMode(const VulkanContext& ctx, Window& window) : m_ctx(ctx), m_window(window)
{
}

void StereoMode::set_enabled(bool enabled)
{
    if (enabled && !m_wanted)
    {
        panel_open = m_focus_panel = true;
    }
    m_wanted = enabled;
}

void StereoMode::move_out(float steps)
{
    float& in_front = settings.depth.in_front;
    in_front = std::clamp(in_front + 0.1f * steps, stereo::DepthSettings::least, stereo::DepthSettings::most);
}

void StereoMode::load_settings(const std::filesystem::path& file, bool save)
{
    m_settings_file = save ? file : std::filesystem::path();
    settings = stereo::load_stereo_settings(file);
    m_saved = settings;
}

void StereoMode::save_settings()
{
    if (!m_settings_file.empty() && settings != m_saved)
    {
        stereo::save_stereo_settings(settings, m_settings_file);
        m_saved = settings;
        viewer_log.info("Saved the stereo settings to {}", m_settings_file.string());
    }
}

void StereoMode::handle_event(const SDL_Event& event)
{
    if (event.type >= SDL_EVENT_DISPLAY_FIRST && event.type <= SDL_EVENT_DISPLAY_LAST)
    {
        m_displays_changed = true;
    }
}

void StereoMode::update(float dt)
{
    m_dt = m_window.headless() ? 1e9f : dt; // (images for files are for where the eyes end up)
    m_moving = false;
    if (m_on != m_wanted)
    {
        m_on = m_wanted;
        m_displays_changed = true;
        m_test.reset();
        viewer_log.info("Stereo: {}", m_on ? "on" : "off");
    }
    m_display = nullptr;
    if (!m_on || m_window.headless())
    {
        return;
    }
    if (std::exchange(m_displays_changed, false))
    {
        m_displays = list_displays();
    }
    const SDL_DisplayID here = SDL_GetDisplayForWindow(m_window.handle());
    const auto it =
        std::find_if(m_displays.begin(), m_displays.end(), [here](const DisplayInfo& d) { return d.id == here; });
    m_display = it != m_displays.end() ? &*it : nullptr;
}

std::optional<float> StereoMode::field_of_view() const
{
    return m_on ? std::optional(settings.field_of_view * std::numbers::pi_v<float> / 180.0f) : std::nullopt;
}

void StereoMode::prepare(std::unique_ptr<StereoView>& view, VkSampleCountFlagBits samples) const
{
    if (m_on && !view)
    {
        view = std::make_unique<StereoView>(m_ctx, samples);
        if (!m_window.headless())
        {
            view->picture.set_max_sorting_ms(ViewportRenderer::window_sorting_ms);
        }
    }
    else if (!m_on && view)
    {
        m_ctx.wait_idle();
        view.reset();
    }
}

stereo::Mix StereoMode::window_mix() const
{
    return settings.mix(in_window(0.0f).display);
}

float StereoMode::viewer_distance(std::optional<float> seen, float usual) const
{
    if (seen)
    {
        return *seen;
    }
    const float known = settings.calibration(m_display ? m_display->name : std::string()).distance;
    return known > 0.0f ? known : usual;
}

StereoMode::Place StereoMode::in_window(float height) const
{
    const Eigen::Vector2f usual{597.0f, 336.0f}; // mm (27 inches)
    if (m_window.headless())
    {
        // The image stands for a whole display.
        int w = 1, h = 1;
        m_window.framebuffer_size(w, h);
        return {{}, usual.y() * height / float(std::max(h, 1))};
    }
    if (!m_display || m_display->bounds.w <= 0)
    {
        return {{}, height * usual.x() / 1920.0f};
    }
    const float known = settings.calibration(m_display->name).width;
    const float width = known > 0.0f ? known : m_display->size_mm.value_or(usual).x();
    return {m_display->name, height * width / float(m_display->bounds.w)};
}

bool StereoMode::record_test(VkCommandBuffer cb, StereoView& view, const Place& place) const
{
    if (!testing())
    {
        return false;
    }
    stereo::StereoSettings s = settings;
    stereo::DisplayCalibration calibration = s.calibration(place.display);
    if (*m_test == StereoPicture::Test::GhostsLeft || *m_test == StereoPicture::Test::GhostsRight)
    {
        calibration.with(s.glasses).lift_black = 1.0f; // or there is nothing to take the ghosts from
        s.set_calibration(calibration);
    }
    view.picture.record_test(cb, *m_test, s.depth.most_depth, s.mix(place.display));
    return true;
}

void StereoMode::record(VkCommandBuffer cb, StereoView& view, const ViewportRenderer& left, const Camera& camera,
                        const Shown& shown, const Place& place, const Vector3f& across)
{
    if (!left.ready() || record_test(cb, view, place))
    {
        return;
    }
    const Frustum middle = camera.frustum(left.aspect());
    std::optional<float> screen;
    if (camera.window && !camera.head) // the view is a real window, and there it is
    {
        screen = (camera.window_center() - camera.eye()).dot(camera.forward());
    }
    const DepthRange visible = depths(middle, camera, shown);
    m_moving = !view.depths.update(middle, visible, m_dt) || m_moving;
    view.eyes = stereo::choose_eyes(middle, place.height, view.depths.range(), settings.depth, screen);
    const std::array eyes{stereo::eye_of(middle, view.eyes, -1.0f, across),
                          stereo::eye_of(middle, view.eyes, 1.0f, across)};
    const ViewDrawLists& lists = shown.lists;
    view.picture.record(cb, left, middle, eyes, lists.items, lists.glyphs, lists.highlight, shown.settings, shown.marks,
                        shown.room, settings.mix(place.display));
    view.figures = figures(view.eyes, middle, visible, place);
}

void StereoMode::record_pair(VkCommandBuffer cb, StereoView& view, const ViewportRenderer& left,
                             const StereoPicture::Pair& pair, const Shown& shown, const Place& place)
{
    if (!left.ready() || record_test(cb, view, place))
    {
        return;
    }
    const float apart = float((pair.eyes[1].eye - pair.eyes[0].eye).norm());
    const float usual = 15.0f * apart; // about a meter for people
    const Frustum middle =
        stereo::common_picture(pair.eyes, view.eyes.distance > 0.0f ? view.eyes.convergence : 1.0f / usual,
                               left.aspect())
            .middle;
    const float shrink = 1.0f - shown.settings.explode_value();
    const DepthRange visible = visible_depths(middle, shown.lists.items, shrink).value_or(DepthRange{usual, usual});
    m_moving = !view.depths.update(middle, visible, m_dt) || m_moving;
    const float width = place.height * left.aspect();
    view.eyes = {.distance = apart,
                 .convergence = stereo::choose_convergence(middle, width, apart, view.depths.range(), settings.depth)};
    view.picture.record_pair(cb, pair, stereo::common_picture(pair.eyes, view.eyes.convergence, left.aspect()).places,
                             settings.mix(place.display));
    view.figures = figures(view.eyes, middle, visible, place);
}

void StereoMode::draw_ui(bool panels, StereoPanelInfo about)
{
    if (!panels || !panel_open)
    {
        m_test.reset(); // (nobody could switch it off)
        return;
    }
    if (m_focus_panel && ImGui::GetFrameCount() > 3) // (after the start's own focus, see focus_viewport_once())
    {
        m_focus_panel = false;
        ImGui::SetNextWindowFocus();
    }
    about.enabled = enabled();
    about.display = m_display;
    about.viewer_distance = viewer_distance(about.seen_distance, about.viewer_distance);
    if (draw_stereo_panel(settings, about, m_test, &panel_open))
    {
        set_enabled(!enabled());
    }
}

std::string StereoMode::caption() const
{
    return testing() ? stereo_test_text(*m_test) : std::string();
}

} // namespace mesh_tools::viewer

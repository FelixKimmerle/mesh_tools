#include "parallax_mode.hpp"

#include "immersive/parallax/window_box.hpp"
#include "render/png.hpp"
#include "ui/panel_names.hpp"
#include "viewer_log.hpp"
#include "vulkan/context.hpp"

#include <imgui.h>

#include <algorithm>
#include <exception>
#include <format>
#include <utility>

namespace mesh_tools::viewer
{

namespace
{
bool contains(const std::vector<SDL_DisplayID>& displays, SDL_DisplayID id)
{
    return std::find(displays.begin(), displays.end(), id) != displays.end();
}
} // namespace

ParallaxMode::ParallaxMode(const VulkanContext& ctx, Window& window, const ImGuiLayer& ui)
    : m_ctx(ctx), m_window(window), m_ui(ui)
{
    const std::vector<WireVertex> lines = parallax::window_box_lines();
    m_box = Buffer(ctx, lines.size() * sizeof(WireVertex), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT,
                   VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
    m_box.write(lines.data(), lines.size() * sizeof(WireVertex));
    m_box_vertices = static_cast<uint32_t>(lines.size());
    // every camera image wakes the main loop, which may be waiting for events
    if (!window.headless())
    {
        m_parallax.tracking().set_wake([] { Window::wake(); });
    }
}

ParallaxMode::~ParallaxMode()
{
    m_parallax.tracking().stop();
    m_outputs.clear();
    m_ui.make_current();
    m_picture.reset();
}

void ParallaxMode::switch_to(bool enabled)
{
    if (enabled)
    {
        m_displays_changed = true;
        panel_open = m_focus_panel = true;
        if (!m_parallax.fixed_eye)
        {
            tracking::init_cameras();
        }
    }
    m_parallax.set_enabled(enabled);
    if (!enabled)
    {
        m_outputs.clear();
        m_ui.make_current();
        m_picture.reset(); // (the last camera picture does not stay around)
        m_picture_number = 0;
    }
    viewer_log.info("Parallax view: {}", enabled ? "on" : "off");
}

void ParallaxMode::load_settings(const std::filesystem::path& file, bool save)
{
    m_settings_file = save ? file : std::filesystem::path();
    m_parallax.settings = parallax::load_parallax_settings(file);
    m_saved = m_parallax.settings;
}

void ParallaxMode::save_settings()
{
    if (!m_settings_file.empty() && m_parallax.settings != m_saved)
    {
        parallax::save_parallax_settings(m_parallax.settings, m_settings_file);
        m_saved = m_parallax.settings;
        viewer_log.info("Saved the parallax settings to {}", m_settings_file.string());
    }
}

bool ParallaxMode::handle_event(const SDL_Event& event)
{
    if (event.type >= SDL_EVENT_DISPLAY_FIRST && event.type <= SDL_EVENT_DISPLAY_LAST)
    {
        m_displays_changed = true;
    }
    const bool taken = std::any_of(m_outputs.begin(), m_outputs.end(),
                                   [&](const auto& output) { return output && output->handle_event(event); });
    m_ui.make_current();
    if (taken && event.type == SDL_EVENT_KEY_DOWN && event.key.key == SDLK_P && !event.key.repeat)
    {
        // (those windows may have the keyboard)
        if (event.key.mod & SDL_KMOD_SHIFT)
        {
            toggle_box();
        }
        else
        {
            set_enabled(!enabled());
        }
    }
    return taken;
}

const DisplayInfo* ParallaxMode::find_display(SDL_DisplayID id) const
{
    const auto it =
        std::find_if(m_displays.begin(), m_displays.end(), [id](const DisplayInfo& d) { return d.id == id; });
    return it == m_displays.end() ? nullptr : &*it;
}

void ParallaxMode::update_displays()
{
    parallax::ParallaxSettings& s = m_parallax.settings;
    if (m_window.headless())
    {
        // the image stands for a whole display of its shape
        int w = 1, h = 1;
        m_window.framebuffer_size(w, h);
        m_parallax.main_display.size = {s.display_size.y() * float(w) / float(std::max(h, 1)), s.display_size.y()};
        return;
    }
    if (std::exchange(m_displays_changed, false))
    {
        m_displays = list_displays();
        for (const DisplayInfo& d : m_displays)
        {
            viewer_log.info("Display {}: {}x{}{}", d.name, d.bounds.w, d.bounds.h,
                            d.size_mm ? std::format(", {:.0f} x {:.0f} mm", d.size_mm->x(), d.size_mm->y())
                                      : std::string(", unknown size"));
        }
    }
    m_main_display = SDL_GetDisplayForWindow(m_window.handle());
    if (const DisplayInfo* main = find_display(m_main_display))
    {
        if (s.auto_display_size && main->size_mm)
        {
            s.display_size = *main->size_mm;
        }
        m_placement = window_placement(m_window.handle(), *main);
    }
    m_parallax.main_display.size = s.display_size;
}

parallax::ViewRect ParallaxMode::view_rect(const View& view) const
{
    Eigen::Vector2f display; // in window coordinates
    if (m_window.headless())
    {
        int w = 1, h = 1;
        m_window.framebuffer_size(w, h);
        display = {float(w), float(h)};
    }
    else
    {
        const DisplayInfo* main = find_display(m_main_display);
        if (!main || main->bounds.w <= 0 || main->bounds.h <= 0)
        {
            return {.center = Eigen::Vector2f::Zero(), .size = m_parallax.main_display.size};
        }
        display = {float(main->bounds.w), float(main->bounds.h)};
    }
    const Eigen::Vector2f mm = m_parallax.main_display.size.cwiseQuotient(display);
    const Eigen::Vector2f middle = m_placement.origin + view.origin + 0.5f * view.size - 0.5f * display;
    return {.center = {middle.x() * mm.x(), -middle.y() * mm.y()}, .size = view.size.cwiseProduct(mm)};
}

bool ParallaxMode::update(float dt, const std::vector<View>& views, size_t active)
{
    if (m_wanted != m_parallax.enabled())
    {
        switch_to(m_wanted);
    }
    if (m_parallax.showing())
    {
        update_displays();
    }
    m_parallax.update(tracking::steady_seconds(), dt);
    m_active = active < views.size() ? views[active] : View{};
    for (size_t i = 0; i < views.size(); ++i)
    {
        const View& v = views[i];
        if (!m_parallax.showing() || v.size.x() < 2.0f || v.size.y() < 2.0f)
        {
            v.camera->window.reset();
            continue;
        }
        const parallax::ViewRect rect = view_rect(v);
        v.camera->window = m_parallax.main_window(*v.camera, rect);
        if (i == active)
        {
            m_main_rect = rect;
        }
    }

    const auto& frame = m_parallax.frame();
    if (frame && m_parallax.settings.show_camera && frame->number != m_picture_number && frame->preview.width > 0)
    {
        if (!m_picture)
        {
            m_picture = std::make_unique<StreamingTexture>(m_ctx);
        }
        m_picture->set_pixels(uint32_t(frame->preview.width), uint32_t(frame->preview.height), frame->preview.rgb);
        m_picture_number = frame->number;
    }
    return m_parallax.moving();
}

bool ParallaxMode::settled() const
{
    constexpr uint64_t first_pictures = 10; // the filters have settled
    const auto& p = m_parallax;
    if (m_wanted != p.enabled())
    {
        return false; // switched with the next frame
    }
    return !p.enabled() || p.fixed_eye || (p.frame() && p.frame()->number >= first_pictures) ||
           p.tracking().state() == tracking::TrackingState::Failed;
}

void ParallaxMode::draw_ui(bool panels)
{
    if (m_parallax.enabled() && m_parallax.settings.show_camera && !m_parallax.fixed_eye && m_active.size.x() > 100.0f)
    {
        const ImVec2 origin = ImGui::GetMainViewport()->Pos;
        const ImVec2 min(origin.x + m_active.origin.x(), origin.y + m_active.origin.y());
        draw_camera_view(m_parallax, m_picture && m_picture->valid() ? m_picture->texture_id() : ImTextureID{}, min,
                         ImVec2(min.x + m_active.size.x(), min.y + m_active.size.y()));
    }
    if (!panels || !panel_open)
    {
        return;
    }
    if (m_focus_panel && ImGui::GetFrameCount() > 3) // (after the start's own focus, see focus_viewport_once())
    {
        m_focus_panel = false;
        ImGui::SetNextWindowFocus();
    }
    const ParallaxPanelInfo info{.displays = &m_displays,
                                 .main_display = m_main_display,
                                 .placement_exact = m_placement.exact || !m_parallax.showing(),
                                 .fullscreen = m_window.fullscreen()};
    const ParallaxPanelActions actions = draw_parallax_panel(m_parallax, info, m_panel, &panel_open);
    if (actions.toggle)
    {
        set_enabled(!enabled());
    }
    if (actions.toggle_fullscreen)
    {
        m_window.set_fullscreen(!m_window.fullscreen());
    }
}

std::optional<MarkItem> ParallaxMode::box(const Camera& camera, float aspect) const
{
    if (!m_parallax.settings.box || !m_parallax.showing() || !camera.window)
    {
        return std::nullopt;
    }
    MarkItem item;
    item.vertices = &m_box;
    item.count = m_box_vertices;
    item.edges = true;
    item.smooth = true; // the eyes never rest
    item.color = {0.55f, 0.62f, 0.68f, 0.2f * m_parallax.amount()};
    item.size = 1.5f;
    item.model = parallax::window_box_model(camera, aspect).cast<double>();
    return item;
}

void ParallaxMode::update_outputs(VkSampleCountFlagBits samples)
{
    std::vector<parallax::OutputSettings>& outputs = m_parallax.settings.outputs;
    m_outputs.resize(outputs.size());
    std::vector<SDL_DisplayID> taken{m_main_display};
    for (size_t i = 0; i < outputs.size(); ++i)
    {
        parallax::OutputSettings& o = outputs[i];
        std::unique_ptr<OutputWindow>& window = m_outputs[i];
        if (window && window->should_close())
        {
            o.open = false;
        }
        // The display it asks for, else the first one without a window. While that one is not
        // connected there is no window.
        const DisplayInfo* display = nullptr;
        for (const DisplayInfo& d : m_displays)
        {
            if (!display && !contains(taken, d.id) && (o.display.empty() || d.name == o.display))
            {
                display = &d;
            }
        }
        if (display && o.auto_size && display->size_mm)
        {
            o.pose.size = *display->size_mm;
        }
        if (!m_parallax.enabled() || !o.open || !display)
        {
            window.reset();
            continue;
        }
        taken.push_back(display->id);
        if (window && (window->display() != display->id || window->samples() != samples))
        {
            window.reset();
        }
        if (!window)
        {
            try
            {
                window = std::make_unique<OutputWindow>(m_ctx, display->id,
                                                        std::format("mesh_viewer: display {}", i + 2), samples);
            }
            catch (const std::exception& e)
            {
                viewer_log.error("No window on display {}: {}", display->name, e.what());
                o.open = false;
            }
        }
    }
}

void ParallaxMode::move_out(float steps)
{
    float& behind = m_parallax.settings.behind;
    behind = std::clamp(behind - 0.05f * steps, parallax::least_behind, parallax::most_behind);
}

void ParallaxMode::draw_outputs(
    Camera& main, VkSampleCountFlagBits samples, const StereoMode& stereo,
    const std::function<void(VkCommandBuffer, const Output&)>& record)
{
    if (m_window.headless() || (m_parallax.settings.outputs.empty() && m_outputs.empty()))
    {
        return;
    }
    update_outputs(samples);
    for (size_t i = 0; i < m_outputs.size() && main.window; ++i)
    {
        if (m_outputs[i])
        {
            const Camera camera = m_parallax.output_camera(i, main, m_main_rect);
            const DisplayInfo* display = find_display(m_outputs[i]->display());
            const StereoMode::Place place{display ? display->name : std::string(),
                                          m_parallax.settings.outputs[i].pose.size.y()};
            move_out(m_outputs[i]->draw(main, "Esc closes this window, P ends the parallax view", stereo,
                                        [&](VkCommandBuffer cb, const ViewportRenderer& renderer, StereoView* view) {
                                            record(cb, {renderer, camera, view, place, m_parallax.across(i + 1)});
                                        }));
        }
    }
    m_ui.make_current();
}

void ParallaxMode::present_outputs()
{
    for (const auto& output : m_outputs)
    {
        if (output)
        {
            output->present();
        }
    }
}

void ParallaxMode::request_captures()
{
    for (const auto& output : m_outputs)
    {
        if (output)
        {
            output->request_capture();
        }
    }
}

void ParallaxMode::save_captures(const std::filesystem::path& screenshot)
{
    for (size_t i = 0; i < m_outputs.size(); ++i)
    {
        const auto capture = m_outputs[i] ? m_outputs[i]->take_capture() : std::nullopt;
        if (!capture)
        {
            continue;
        }
        std::filesystem::path path = screenshot;
        path.replace_filename(std::format("{}_display{}.png", screenshot.stem().string(), i + 2));
        if (write_png(path, capture->width, capture->height, capture->rgba))
        {
            viewer_log.info("Screenshot saved: {}", path.string());
        }
    }
}

} // namespace mesh_tools::viewer

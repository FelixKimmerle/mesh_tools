#pragma once

#include "output_window.hpp"
#include "immersive/parallax/parallax_controller.hpp"
#include "platform/displays.hpp"
#include "render/viewport_renderer.hpp"
#include "ui/parallax_ui.hpp"
#include "vulkan/buffer.hpp"
#include "vulkan/streaming_texture.hpp"

#include <Eigen/Dense>

#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

class VulkanContext;

// The parallax view as part of the application (off until switched on): the camera above the display
// follows the viewer's eyes, and the 3D views become windows into the scene. Connects the
// ParallaxController to the window, the displays, the user interface and the settings file.
class ParallaxMode
{
  public:
    // A 3D view of the main window: its camera, and where it is (window coordinates).
    struct View
    {
        Camera* camera = nullptr;
        Eigen::Vector2f origin = Eigen::Vector2f::Zero();
        Eigen::Vector2f size = Eigen::Vector2f::Zero();
    };

    // `ui`: of the main window (the camera picture belongs to it; its context stays current).
    ParallaxMode(const VulkanContext& ctx, Window& window, const ImGuiLayer& ui);
    ~ParallaxMode();
    ParallaxMode(const ParallaxMode&) = delete;
    ParallaxMode& operator=(const ParallaxMode&) = delete;

    parallax::ParallaxController& controller()
    {
        return m_parallax;
    }
    bool enabled() const
    {
        return m_wanted;
    }
    void set_enabled(bool enabled) // from the next update() on (the frame in the making is not disturbed)
    {
        m_wanted = enabled;
    }
    void toggle_box()
    {
        m_parallax.settings.box = !m_parallax.settings.box;
    }
    void move_out(float steps); // of the mouse wheel: the scene comes out of the display (< 0: goes into it)
    bool panel_open = false;

    // The settings file. `save`: save_settings() writes it if something changed.
    void load_settings(const std::filesystem::path& file, bool save);
    void save_settings();

    // True if the event was for one of the other displays' windows.
    bool handle_event(const SDL_Event& event);

    // Once per frame, before the user interface: sets Camera::window of all views. True while the
    // picture changes (render on demand).
    bool update(float dt, const std::vector<View>& views, size_t active);
    // The camera's first pictures have arrived, or there will be none (batch screenshots).
    bool settled() const;

    // The panel and the camera picture over the active view (the last update()'s).
    void draw_ui(bool panels);
    // The grid box behind the window of this view, if it is on (Shift+P).
    std::optional<MarkItem> box(const Camera& camera, float aspect) const;

    // Before the main window's pass: uploads the camera picture.
    void record(VkCommandBuffer cb)
    {
        if (m_picture)
        {
            m_picture->record(cb);
        }
    }
    // Draws the windows on the other displays, `record` with what each needs.
    struct Output
    {
        const ViewportRenderer& renderer;
        const Camera& camera;
        StereoView* stereo = nullptr; // while stereo is on
        StereoMode::Place place;
        Eigen::Vector3f across; // stereo::eye_of()
    };
    void draw_outputs(Camera& main, VkSampleCountFlagBits samples, const StereoMode& stereo,
                      const std::function<void(VkCommandBuffer, const Output&)>& record);
    void present_outputs();
    // Screenshots of the other displays, next to the one of the 3D view: "<name>_display2.png", ...
    void request_captures();
    void save_captures(const std::filesystem::path& screenshot);

  private:
    void switch_to(bool enabled);
    void update_displays();
    void update_outputs(VkSampleCountFlagBits samples);
    parallax::ViewRect view_rect(const View& view) const;
    const DisplayInfo* find_display(SDL_DisplayID id) const;

    const VulkanContext& m_ctx;
    Window& m_window;
    const ImGuiLayer& m_ui;
    bool m_wanted = false; // on, as soon as the next frame starts
    parallax::ParallaxController m_parallax;
    std::filesystem::path m_settings_file;
    parallax::ParallaxSettings m_saved;

    std::vector<DisplayInfo> m_displays;
    bool m_displays_changed = true;
    SDL_DisplayID m_main_display = 0;
    WindowPlacement m_placement;
    parallax::ViewRect m_main_rect; // of the active view
    View m_active;

    ParallaxPanelState m_panel;
    bool m_focus_panel = false;
    std::unique_ptr<StreamingTexture> m_picture; // the camera's
    uint64_t m_picture_number = 0;
    Buffer m_box;
    uint32_t m_box_vertices = 0;
    std::vector<std::unique_ptr<OutputWindow>> m_outputs; // one per ParallaxSettings::outputs, null: closed
};

} // namespace mesh_tools::viewer

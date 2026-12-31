#pragma once

#include "app/stereo_mode.hpp"
#include "platform/window.hpp"
#include "render/viewport_renderer.hpp"
#include "ui/imgui_layer.hpp"
#include "vulkan/swapchain.hpp"

#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace mesh_tools::viewer
{

class Camera;
class VulkanContext;

// A fullscreen window on another display that shows nothing but a 3D view (the parallax view across
// several displays). The application's window pumps the events and passes on the ones for this one.
class OutputWindow
{
  public:
    OutputWindow(const VulkanContext& ctx, SDL_DisplayID display, const std::string& title,
                 VkSampleCountFlagBits samples);
    ~OutputWindow();
    OutputWindow(const OutputWindow&) = delete;
    OutputWindow& operator=(const OutputWindow&) = delete;

    // True if the event was for this window.
    bool handle_event(const SDL_Event& event);
    bool should_close() const // Esc, or closed by the desktop
    {
        return m_should_close;
    }
    SDL_DisplayID display() const
    {
        return m_display;
    }
    VkSampleCountFlagBits samples() const // as asked for
    {
        return m_samples;
    }

    // Draws one frame: `record` renders the 3D view into the renderer it gets (before the window's
    // own pass), or with the StereoView if there is one. `hint`: shown at the bottom for the first
    // seconds. Mouse input turns, pans and zooms `camera`. Leaves this window's ImGui context current. Returns the
    // steps of the mouse wheel with Shift: out of the display.
    float draw(Camera& camera, const std::string& hint, const StereoMode& stereo,
               const std::function<void(VkCommandBuffer, const ViewportRenderer&, StereoView*)>& record);
    // After every window has been drawn.
    void present();
    // The image of the next frame (Swapchain::request_capture()).
    void request_capture()
    {
        m_swapchain.request_capture();
    }
    std::optional<Swapchain::Capture> take_capture()
    {
        return m_swapchain.take_capture();
    }

  private:
    const VulkanContext& m_ctx;
    SDL_DisplayID m_display;
    VkSampleCountFlagBits m_samples;
    Window m_window;
    Swapchain m_swapchain;
    ImGuiLayer m_imgui;
    std::unique_ptr<ViewportRenderer> m_renderer;
    std::unique_ptr<StereoView> m_stereo; // while stereo is on
    bool m_should_close = false;
    bool m_drawn = false;
    float m_age = 0.0f; // seconds
};

} // namespace mesh_tools::viewer

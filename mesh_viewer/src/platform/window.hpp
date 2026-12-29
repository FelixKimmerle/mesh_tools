#pragma once

#include <SDL3/SDL.h>
#include <volk.h>

#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace mesh_tools::viewer
{

struct WindowConfig
{
    std::string title = "mesh_viewer";
    int width = 1280; // logical size, scaled by the display content scale
    int height = 800;
    // No OS window at all (batch screenshots that must not disturb the desktop): no events,
    // a fixed framebuffer of width x height pixels, no Vulkan surface. Needs no display.
    bool headless = false;
    // Another window of a program that has one already (which owns SDL and pumps the events; see
    // Window::event_window_id()), fullscreen on this display.
    SDL_DisplayID secondary_on = 0;
};

// The OS window: owns SDL (init / quit; not a secondary window), the SDL_Window and the event pump.
//
// Events are forwarded to ImGui (when an ImGui context exists) and then to an
// optional application handler.
class Window
{
  public:
    explicit Window(const WindowConfig& config = {});
    ~Window();

    Window(const Window&) = delete;
    Window& operator=(const Window&) = delete;

    // Instance extensions SDL needs to create Vulkan surfaces for this window.
    std::vector<const char*> required_vulkan_extensions() const;

    // Creates a surface for this window; the caller owns it.
    VkSurfaceKHR create_surface(VkInstance instance) const;

    using EventHandler = std::function<void(const SDL_Event&)>;
    void set_event_handler(EventHandler handler)
    {
        m_event_handler = std::move(handler);
    }

    // Processes all pending events (returns how many there were, without wake() calls). Sets should_close() on quit / close requests.
    int poll_events();
    // Blocks until an event is pending (left queued) or `timeout_ms` passed: false on the timeout.
    bool wait_event(int timeout_ms) const;

    void show();
    void set_fullscreen(bool fullscreen);
    bool fullscreen() const;
    bool maximized() const;
    // Wakes wait_event(), from any thread. Does not count as an event of the user (poll_events()).
    static void wake();
    // The window an event belongs to (SDL_WindowID); 0: none in particular.
    static SDL_WindowID event_window_id(const SDL_Event& event);
    void request_close()
    {
        m_should_close = true;
    }
    bool should_close() const
    {
        return m_should_close;
    }
    bool is_minimized() const;
    void framebuffer_size(int& width, int& height) const;
    float content_scale() const
    {
        return m_content_scale;
    }
    SDL_Window* handle() const
    {
        return m_window;
    }
    bool headless() const
    {
        return m_headless;
    }

  private:
    SDL_Window* m_window = nullptr;
    float m_content_scale = 1.0f;
    bool m_headless = false;
    bool m_secondary = false;
    int m_headless_width = 0, m_headless_height = 0;
    bool m_should_close = false;
    EventHandler m_event_handler;
};

} // namespace mesh_tools::viewer

#include "window.hpp"

#include <SDL3/SDL_vulkan.h>
#include <imgui.h>
#include <imgui_impl_sdl3.h>

#include <stdexcept>
#include <string>

namespace mesh_tools::viewer
{

Window::Window(const WindowConfig& config)
    : m_headless(config.headless), m_headless_width(config.width), m_headless_height(config.height)
{
    if (m_headless)
    {
        return; // no SDL video: nothing can show up, take focus or need a display
    }
    // The Wayland app id / X11 WM_CLASS: desktops match it to the .desktop file of the same name
    // (packaging/linux) for the icon and name in the dock and task switcher.
    SDL_SetAppMetadata("mesh_viewer", nullptr, "io.github.felixkimmerle.MeshViewer");
    if (!SDL_Init(SDL_INIT_VIDEO | SDL_INIT_GAMEPAD))
    {
        throw std::runtime_error(std::string("SDL_Init failed: ") + SDL_GetError());
    }
    // Without a display SDL may fall back to drivers that show nothing: a window there would
    // never be seen nor closed.
    const char* driver = SDL_GetCurrentVideoDriver();
    const std::string video = driver ? driver : "";
    if (video.empty() || video == "offscreen" || video == "dummy")
    {
        SDL_Quit();
        throw std::runtime_error("no display to open a window on (SDL video driver: '" + video + "')");
    }

    m_content_scale = SDL_GetDisplayContentScale(SDL_GetPrimaryDisplay());
    if (m_content_scale <= 0.0f)
    {
        m_content_scale = 1.0f;
    }

    const SDL_WindowFlags flags =
        SDL_WINDOW_VULKAN | SDL_WINDOW_RESIZABLE | SDL_WINDOW_HIDDEN | SDL_WINDOW_HIGH_PIXEL_DENSITY;
    m_window = SDL_CreateWindow(config.title.c_str(), int(config.width * m_content_scale),
                                int(config.height * m_content_scale), flags);
    if (!m_window)
    {
        const std::string error = SDL_GetError();
        SDL_Quit();
        throw std::runtime_error("SDL_CreateWindow failed: " + error);
    }
}

Window::~Window()
{
    if (m_headless)
    {
        return;
    }
    if (m_window)
    {
        SDL_DestroyWindow(m_window);
    }
    SDL_Quit();
}

std::vector<const char*> Window::required_vulkan_extensions() const
{
    if (m_headless)
    {
        return {};
    }
    Uint32 count = 0;
    const char* const* names = SDL_Vulkan_GetInstanceExtensions(&count);
    if (!names)
    {
        throw std::runtime_error(std::string("SDL_Vulkan_GetInstanceExtensions failed: ") + SDL_GetError());
    }
    return std::vector<const char*>(names, names + count);
}

VkSurfaceKHR Window::create_surface(VkInstance instance) const
{
    VkSurfaceKHR surface = VK_NULL_HANDLE;
    if (!SDL_Vulkan_CreateSurface(m_window, instance, nullptr, &surface))
    {
        throw std::runtime_error(std::string("SDL_Vulkan_CreateSurface failed: ") + SDL_GetError());
    }
    return surface;
}

bool Window::wait_event(int timeout_ms) const
{
    if (m_headless)
    {
        return false;
    }
    return SDL_WaitEventTimeout(nullptr, timeout_ms); // the event stays queued for poll_events()
}

int Window::poll_events()
{
    if (m_headless)
    {
        return 0;
    }
    int count = 0;
    SDL_Event event;
    while (SDL_PollEvent(&event))
    {
        ++count;
        if (ImGui::GetCurrentContext())
        {
            ImGui_ImplSDL3_ProcessEvent(&event);
        }

        if (event.type == SDL_EVENT_QUIT)
        {
            m_should_close = true;
        }
        if (event.type == SDL_EVENT_WINDOW_CLOSE_REQUESTED && event.window.windowID == SDL_GetWindowID(m_window))
        {
            m_should_close = true;
        }

        if (m_event_handler)
        {
            m_event_handler(event);
        }
    }
    return count;
}

void Window::show()
{
    if (m_headless)
    {
        return;
    }
    SDL_SetWindowPosition(m_window, SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED);
    SDL_ShowWindow(m_window);
}

bool Window::is_minimized() const
{
    if (m_headless)
    {
        return false;
    }
    return (SDL_GetWindowFlags(m_window) & SDL_WINDOW_MINIMIZED) != 0;
}

void Window::framebuffer_size(int& width, int& height) const
{
    if (m_headless)
    {
        width = m_headless_width;
        height = m_headless_height;
        return;
    }
    SDL_GetWindowSizeInPixels(m_window, &width, &height);
}

} // namespace mesh_tools::viewer

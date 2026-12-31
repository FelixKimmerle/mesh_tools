#include "output_window.hpp"

#include "render/camera.hpp"
#include "vulkan/context.hpp"

#include <imgui.h>
#include <imgui_impl_sdl3.h>

#include <algorithm>
#include <utility>

namespace mesh_tools::viewer
{

namespace
{

WindowConfig window_config(SDL_DisplayID display, const std::string& title)
{
    SDL_Rect bounds{0, 0, 1280, 720};
    SDL_GetDisplayBounds(display, &bounds);
    WindowConfig c;
    c.title = title;
    c.width = bounds.w;
    c.height = bounds.h;
    c.secondary_on = display;
    return c;
}

std::pair<int, int> framebuffer_size(const Window& window)
{
    int w = 0, h = 0;
    window.framebuffer_size(w, h);
    return {w, h};
}

} // namespace

OutputWindow::OutputWindow(const VulkanContext& ctx, SDL_DisplayID display, const std::string& title,
                           VkSampleCountFlagBits samples)
    : m_ctx(ctx), m_display(display), m_samples(samples), m_window(window_config(display, title)),
      m_swapchain(ctx, m_window.create_surface(ctx.instance()), framebuffer_size(m_window).first,
                  framebuffer_size(m_window).second),
      m_imgui(m_window, ctx, m_swapchain), m_renderer(std::make_unique<ViewportRenderer>(ctx, samples))
{
    // The main window waits for its display; waiting for a second one as well would tie both to the
    // slower one.
    m_swapchain.set_vsync(false);
    m_swapchain.set_clear_color({0.0f, 0.0f, 0.0f, 1.0f});
    m_renderer->set_max_sorting_ms(ViewportRenderer::window_sorting_ms);
    m_window.show();
}

OutputWindow::~OutputWindow()
{
    m_ctx.wait_idle();
    m_imgui.make_current(); // the renderer's texture belongs to it
    m_stereo.reset();
    m_renderer.reset();
}

bool OutputWindow::handle_event(const SDL_Event& event)
{
    if (Window::event_window_id(event) != SDL_GetWindowID(m_window.handle()))
    {
        return false;
    }
    m_imgui.make_current();
    ImGui_ImplSDL3_ProcessEvent(&event);
    if (event.type == SDL_EVENT_WINDOW_CLOSE_REQUESTED ||
        (event.type == SDL_EVENT_KEY_DOWN && event.key.key == SDLK_ESCAPE))
    {
        m_should_close = true;
    }
    return true;
}

float OutputWindow::draw(Camera& camera, const std::string& hint, const StereoMode& stereo,
                         const std::function<void(VkCommandBuffer, const ViewportRenderer&, StereoView*)>& record)
{
    const auto [width, height] = framebuffer_size(m_window);
    m_drawn = false;
    if (width <= 0 || height <= 0)
    {
        return 0.0f;
    }
    m_swapchain.update(width, height);
    m_imgui.make_current();
    stereo.prepare(m_stereo, m_samples);
    m_imgui.begin_frame();
    m_renderer->resize(static_cast<uint32_t>(width), static_cast<uint32_t>(height));
    if (m_stereo)
    {
        m_stereo->picture.resize(*m_renderer);
    }

    const ImGuiIO& io = ImGui::GetIO();
    if (m_renderer->ready())
    {
        ImGui::GetBackgroundDrawList()->AddImage(m_stereo ? m_stereo->picture.texture_id() : m_renderer->texture_id(),
                                                 ImVec2(0.0f, 0.0f), io.DisplaySize);
    }
    if (ImGui::IsMouseDragging(ImGuiMouseButton_Left, 0.0f))
    {
        camera.orbit(io.MouseDelta.x, io.MouseDelta.y);
    }
    if (ImGui::IsMouseDragging(ImGuiMouseButton_Middle, 0.0f))
    {
        camera.pan(io.MouseDelta.x, io.MouseDelta.y, io.DisplaySize.y);
    }
    const float moved_out = io.KeyShift ? io.MouseWheel : 0.0f;
    if (io.MouseWheel != 0.0f && !io.KeyShift)
    {
        camera.zoom(io.MouseWheel);
    }
    m_age += std::min(io.DeltaTime, 0.1f);
    const float alpha = std::clamp(5.0f - m_age, 0.0f, 1.0f);
    if (alpha > 0.0f && !hint.empty())
    {
        const ImVec2 size = ImGui::CalcTextSize(hint.c_str());
        const ImVec2 at(0.5f * (io.DisplaySize.x - size.x), io.DisplaySize.y - 3.0f * size.y);
        ImDrawList* dl = ImGui::GetForegroundDrawList();
        dl->AddRectFilled(ImVec2(at.x - 12.0f, at.y - 6.0f), ImVec2(at.x + size.x + 12.0f, at.y + size.y + 6.0f),
                          IM_COL32(0, 0, 0, int(170.0f * alpha)), 6.0f);
        dl->AddText(at, IM_COL32(255, 255, 255, int(255.0f * alpha)), hint.c_str());
    }
    if (ImDrawData* data = m_imgui.end_frame())
    {
        m_swapchain.render(data, [&](VkCommandBuffer cb) { record(cb, *m_renderer, m_stereo.get()); });
        m_drawn = true;
    }
    return moved_out;
}

void OutputWindow::present()
{
    if (m_drawn)
    {
        m_swapchain.present();
    }
}

} // namespace mesh_tools::viewer

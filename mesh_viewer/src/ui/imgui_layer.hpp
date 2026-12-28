#pragma once

#include <imgui.h>
#include <volk.h>

#include <cstdint>

struct ImPlotContext;

namespace mesh_tools::viewer
{

// When this goes out of scope, the ImGui and ImPlot contexts are current again that were before, also after an
// exception. For everything that uses another ImGuiLayer in the middle of the window's own work.
class KeepImGuiContext
{
  public:
    KeepImGuiContext();
    ~KeepImGuiContext();
    KeepImGuiContext(const KeepImGuiContext&) = delete;
    KeepImGuiContext& operator=(const KeepImGuiContext&) = delete;

  private:
    ImGuiContext* m_context;
    ImPlotContext* m_plot_context;
};

class Window;
class VulkanContext;
class Swapchain;

// Owns the ImGui context and its SDL3 + Vulkan backends, loads fonts and
// applies theme + DPI scaling. Must outlive every ImGui texture
// (e.g. RenderTarget) and be destroyed before the Swapchain / VulkanContext.
class ImGuiLayer
{
  public:
    ImGuiLayer(const Window& window, const VulkanContext& ctx, const Swapchain& swapchain);
    // Without a window: draws into `render_pass` (an offscreen image, see ImageFrame);
    // frames start with begin_offscreen_frame().
    ImGuiLayer(const VulkanContext& ctx, VkRenderPass render_pass, float scale = 1.0f);
    ~ImGuiLayer();

    ImGuiLayer(const ImGuiLayer&) = delete;
    ImGuiLayer& operator=(const ImGuiLayer&) = delete;

    void begin_frame();
    // Offscreen: the display is `width` x `height` pixels, `dt` seconds after the last frame.
    void begin_offscreen_frame(float width, float height, float dt = 1.0f / 60.0f);
    // Finalizes the frame. Returns nullptr if there is nothing to draw (minimized).
    ImDrawData* end_frame();
    // Ends a frame that something went wrong in: closes the windows and groups that are still open, draws nothing.
    void abandon_frame();
    // Renders extra platform windows when multi-viewports are enabled.
    void render_platform_windows();

    // Pixel font of the viewport id labels (nothing-font-5x7); the default font if it is missing.
    static ImFont* label_font();

    // Makes this layer's ImGui (and ImPlot) context the current one. Frames do it themselves;
    // needed when several layers live in one process (offscreen images and Python windows).
    void make_current() const;

  private:
    ImGuiLayer(const VulkanContext& ctx, VkRenderPass render_pass, uint32_t min_image_count, uint32_t image_count,
               float scale, const Window* window);

    const Window* m_window = nullptr; // null: offscreen
    ImGuiContext* m_context = nullptr;
    ImPlotContext* m_plot_context = nullptr;
};

} // namespace mesh_tools::viewer

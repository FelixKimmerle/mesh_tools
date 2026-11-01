#pragma once

#include <imgui.h>

namespace mesh_tools::viewer
{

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
    ~ImGuiLayer();

    ImGuiLayer(const ImGuiLayer&) = delete;
    ImGuiLayer& operator=(const ImGuiLayer&) = delete;

    void begin_frame();
    // Finalizes the frame. Returns nullptr if there is nothing to draw (minimized).
    ImDrawData* end_frame();
    // Renders extra platform windows when multi-viewports are enabled.
    void render_platform_windows();

    // Pixel font of the viewport id labels (nothing-font-5x7); the default font if it is missing.
    static ImFont* label_font();
};

} // namespace mesh_tools::viewer

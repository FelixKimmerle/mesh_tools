#pragma once

#include "imgui_layer.hpp"
#include "vulkan/image.hpp"
#include "vulkan/sampled_image_set.hpp"

#include <volk.h>

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>

struct ImDrawData;

namespace mesh_tools::viewer
{

class VulkanContext;

// An image drawn with ImGui that the scene can show on a rectangle (PictureItem): a menu in VR, labels. It has
// its own ImGui context, so it can be used at any time outside of the window's own widgets:
//
//     canvas.draw(dt, [&] { ImGui:: ... widgets, or its background draw list ... });
//     canvas.record(cb); // before the render pass that shows it
//
// Not drawn again, it keeps its picture. Premultiplied alpha, transparent where nothing is.
class Canvas
{
  public:
    // `scale`: of fonts and widgets (1: 20 px text).
    Canvas(const VulkanContext& ctx, uint32_t width, uint32_t height, float scale);
    ~Canvas();
    Canvas(const Canvas&) = delete;
    Canvas& operator=(const Canvas&) = delete;

    // The mouse of the next draw(): where it is on the canvas (pixels; none: not on it), its left button, and
    // how far its wheel turned.
    void set_mouse(const std::optional<ImVec2>& at, bool pressed, float wheel);
    // ImGui calls in `widgets` go to this canvas. If it throws, the picture stays as it is.
    void draw(double dt, const std::function<void()>& widgets);
    void record(VkCommandBuffer cb);

    VkDescriptorSet texture() const
    {
        return m_texture.set();
    }
    float width() const
    {
        return static_cast<float>(m_width);
    }
    float height() const
    {
        return static_cast<float>(m_height);
    }

  private:
    const VulkanContext& m_ctx;
    uint32_t m_width, m_height;
    Image m_image;
    SampledImageSet m_texture;
    VkRenderPass m_render_pass = VK_NULL_HANDLE;
    VkFramebuffer m_framebuffer = VK_NULL_HANDLE;
    std::unique_ptr<ImGuiLayer> m_imgui;
    ImDrawData* m_drawing = nullptr; // not recorded yet
};

} // namespace mesh_tools::viewer

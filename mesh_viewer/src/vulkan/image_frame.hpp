#pragma once

#include "buffer.hpp"
#include "image.hpp"

#include <vulkan/vulkan.h>

#include <array>
#include <cstdint>
#include <functional>
#include <vector>

struct ImDrawData;

namespace mesh_tools::viewer
{

class VulkanContext;

// An RGBA8 image in CPU memory, rows top to bottom.
struct RgbaImage
{
    uint32_t width = 0;
    uint32_t height = 0;
    std::vector<uint8_t> rgba;
};

// What a window frame is without the window: an offscreen color image that ImGui draws into
// (the 3D view as an ImGui image plus its overlays: legends, id labels), read back to the CPU.
// Used for images without a display (Python, tests). The format matches the usual swapchain
// format, so the ImGui pipeline works for both.
class ImageFrame
{
  public:
    static constexpr VkFormat format = VK_FORMAT_B8G8R8A8_UNORM;

    explicit ImageFrame(const VulkanContext& ctx);
    ~ImageFrame();

    ImageFrame(const ImageFrame&) = delete;
    ImageFrame& operator=(const ImageFrame&) = delete;

    // For the ImGui Vulkan backend (ImGuiLayer's offscreen constructor).
    VkRenderPass render_pass() const
    {
        return m_render_pass;
    }

    // Records `before` (e.g. the 3D view's own render pass), then `draw_data` into a
    // `width` x `height` image cleared to `clear`, submits, waits and reads the image back.
    RgbaImage render(uint32_t width, uint32_t height, ImDrawData* draw_data,
                     const std::function<void(VkCommandBuffer)>& before, const std::array<float, 4>& clear);

  private:
    void resize(uint32_t width, uint32_t height);

    const VulkanContext& m_ctx;
    VkRenderPass m_render_pass = VK_NULL_HANDLE;
    VkFramebuffer m_framebuffer = VK_NULL_HANDLE;
    Image m_color;
    Buffer m_readback;
    uint32_t m_width = 0;
    uint32_t m_height = 0;
};

} // namespace mesh_tools::viewer

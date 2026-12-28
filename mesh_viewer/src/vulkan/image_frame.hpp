#pragma once

#include "buffer.hpp"
#include "image.hpp"

#include <volk.h>

#include <array>
#include <cstdint>
#include <functional>
#include <span>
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

// Reads back an R8G8B8A8_UNORM or _SRGB image, which is and stays in `layout` (its usage includes TRANSFER_SRC).
// Waits for the GPU: for screenshots and tests.
RgbaImage read_image(const VulkanContext& ctx, VkImage image, uint32_t width, uint32_t height, VkImageLayout layout);

// A color image copied into an ImageFrame before the overlays (the 3D view):
// SHADER_READ_ONLY_OPTIMAL before and after, premultiplied alpha.
struct FrameUnderlay
{
    VkImage image = VK_NULL_HANDLE;
    VkExtent2D extent{};
    VkOffset2D offset{}; // where it goes in the frame
};

// What a window frame is without the window: an offscreen color image holding the 3D view
// (copied in) with ImGui overlays drawn on top (legends, titles), read back to the CPU. Used for
// images without a display (Python, tests). The format matches the usual swapchain format, so
// the ImGui pipeline works for both.
//
// Alpha: the image is composed with premultiplied alpha (the 3D view is rendered so, ImGui's
// blending keeps it) and read back as straight alpha, so transparent backgrounds come out right
// where edges, outlines and text are semi-transparent.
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

    // Records `before` (e.g. the 3D view's own render pass), clears a `width` x `height` image
    // to `clear` (straight alpha), copies the `underlays` in, draws `draw_data` over them, submits,
    // waits and reads the image back.
    RgbaImage render(uint32_t width, uint32_t height, ImDrawData* draw_data,
                     const std::function<void(VkCommandBuffer)>& before, const std::array<float, 4>& clear,
                     std::span<const FrameUnderlay> underlays = {});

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

#pragma once

#include "image.hpp"

#include <imgui.h>
#include <volk.h>

#include <array>
#include <cstdint>

namespace mesh_tools::viewer
{

class VulkanContext;

struct RenderTargetDesc
{
    VkFormat color_format = VK_FORMAT_R8G8B8A8_UNORM;
    VkFormat depth_format = VK_FORMAT_D32_SFLOAT;
    // Requested MSAA sample count; clamped to what the device supports.
    VkSampleCountFlagBits samples = VK_SAMPLE_COUNT_4_BIT;
    // The displayed image can be sampled as light, not only as the values of a display (light_view()).
    VkFormat light_format = VK_FORMAT_UNDEFINED; // the sRGB format of `color_format`
    // The depth image can be sampled after end(), too: depth_view(), SHADER_READ_ONLY_OPTIMAL.
    bool keep_depth = false;
};

// Offscreen color + depth target that is displayed as an ImGui image.
//
// With MSAA: multisampled color + depth, resolved into a single-sample color
// image. Without MSAA: the color image is rendered and sampled directly.
// After end() the displayed image is in SHADER_READ_ONLY_OPTIMAL layout.
class RenderTarget
{
  public:
    RenderTarget(const VulkanContext& ctx, const RenderTargetDesc& desc = {});
    ~RenderTarget();

    RenderTarget(const RenderTarget&) = delete;
    RenderTarget& operator=(const RenderTarget&) = delete;

    // (Re)creates the attachments if the size changed. Waits for the device to
    // go idle before destroying the old ones. Returns true if recreated.
    bool resize(uint32_t width, uint32_t height);

    // Begins the render pass and sets viewport and scissor to `part`, the top left of the target. The rest keeps
    // whatever is in it.
    void begin(VkCommandBuffer cb, const std::array<float, 4>& clear_color, VkExtent2D part) const;
    void end(VkCommandBuffer cb) const;

    bool valid() const
    {
        return m_framebuffer != VK_NULL_HANDLE;
    }
    VkRenderPass render_pass() const
    {
        return m_render_pass;
    }
    VkSampleCountFlagBits samples() const
    {
        return m_samples;
    }
    VkExtent2D extent() const
    {
        return {m_width, m_height};
    }
    float aspect() const
    {
        return m_height == 0 ? 1.0f : float(m_width) / float(m_height);
    }
    // The displayed (single-sample) image, SHADER_READ_ONLY_OPTIMAL after end(); it can be the
    // source of a transfer (ImageFrame).
    VkImage displayed_image() const
    {
        return m_resolve.valid() ? m_resolve.handle() : m_color.handle();
    }
    // Its values as they go to a display.
    VkImageView displayed_view() const
    {
        return m_resolve.valid() ? m_resolve.view() : m_color.view();
    }
    // The same, for shaders that need linear colors (RenderTargetDesc::light_format).
    VkImageView light_view() const
    {
        return m_resolve.valid() ? m_resolve.second_view() : m_color.second_view();
    }
    VkImageView depth_view() const // as many samples as samples()
    {
        return m_depth.view();
    }
    // Texture handle for ImGui::Image().
    ImTextureID texture_id() const
    {
        return reinterpret_cast<ImTextureID>(m_texture);
    }

  private:
    void create_render_pass();
    void destroy_attachments();

    const VulkanContext& m_ctx;
    RenderTargetDesc m_desc;
    VkSampleCountFlagBits m_samples = VK_SAMPLE_COUNT_1_BIT;
    VkRenderPass m_render_pass = VK_NULL_HANDLE;

    uint32_t m_width = 0;
    uint32_t m_height = 0;
    Image m_color;   // multisampled when MSAA is on, otherwise the displayed image
    Image m_depth;   // same sample count as m_color
    Image m_resolve; // only with MSAA: the displayed single-sample image
    VkFramebuffer m_framebuffer = VK_NULL_HANDLE;
    VkDescriptorSet m_texture = VK_NULL_HANDLE;
};

} // namespace mesh_tools::viewer

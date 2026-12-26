#include "streaming_texture.hpp"

#include "context.hpp"

#include <imgui_impl_vulkan.h>

#include <vector>

namespace mesh_tools::viewer
{

StreamingTexture::~StreamingTexture()
{
    release();
}

void StreamingTexture::release()
{
    if (m_texture)
    {
        m_ctx.wait_idle();
        ImGui_ImplVulkan_RemoveTexture(m_texture);
        m_texture = VK_NULL_HANDLE;
    }
    m_image = {};
    m_staging = {};
    m_pending = m_drawn = false;
}

void StreamingTexture::set_pixels(uint32_t width, uint32_t height, std::span<const uint8_t> rgb)
{
    const size_t pixels = size_t(width) * height;
    if (pixels == 0 || rgb.size() < pixels * 3)
    {
        return;
    }
    if (!m_image.valid() || m_image.desc().width != width || m_image.desc().height != height)
    {
        release();
        m_image = Image(m_ctx, {width, height, VK_FORMAT_R8G8B8A8_UNORM,
                                VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT, VK_SAMPLE_COUNT_1_BIT,
                                VK_IMAGE_ASPECT_COLOR_BIT});
        for (Buffer& b : m_staging)
        {
            b = Buffer(m_ctx, pixels * 4, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                       VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
        }
        m_texture = ImGui_ImplVulkan_AddTexture(m_image.view(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    }
    std::vector<uint8_t> rgba(pixels * 4, 255);
    for (size_t i = 0; i < pixels; ++i)
    {
        rgba[4 * i] = rgb[3 * i];
        rgba[4 * i + 1] = rgb[3 * i + 1];
        rgba[4 * i + 2] = rgb[3 * i + 2];
    }
    if (!m_pending) // (else: the last one was never copied, replace it)
    {
        m_next = (m_next + 1) % m_staging.size();
    }
    m_staging[m_next].write(rgba.data(), rgba.size());
    m_pending = true;
}

void StreamingTexture::record(VkCommandBuffer cb)
{
    if (!m_pending)
    {
        return;
    }
    m_pending = false;
    VkImageMemoryBarrier barrier{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
    barrier.srcQueueFamilyIndex = barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    barrier.image = m_image.handle();
    barrier.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    // (after the frames before this one have read the old picture)
    barrier.srcAccessMask = m_drawn ? VK_ACCESS_SHADER_READ_BIT : VkAccessFlags(0);
    barrier.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    barrier.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    barrier.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    vkCmdPipelineBarrier(cb, m_drawn ? VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT : VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                         VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0, nullptr, 1, &barrier);
    VkBufferImageCopy copy{};
    copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
    copy.imageExtent = {width(), height(), 1};
    vkCmdCopyBufferToImage(cb, m_staging[m_next].handle(), m_image.handle(), VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1,
                           &copy);
    barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    barrier.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    barrier.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    barrier.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0, nullptr, 0,
                         nullptr, 1, &barrier);
    m_drawn = true;
}

} // namespace mesh_tools::viewer

#include "color_map_texture.hpp"

#include "color_map.hpp"
#include "vulkan/buffer.hpp"
#include "vulkan/context.hpp"
#include "vulkan/vk_check.hpp"

#include <algorithm>
#include <array>
#include <vector>

namespace mesh_tools::viewer
{

ColorMapTexture::ColorMapTexture(const VulkanContext& ctx) : m_ctx(ctx), m_descriptor(ctx, VK_FILTER_LINEAR)
{
    upload();
    m_descriptor.set_image(m_image.view());
}

ColorMapTexture::~ColorMapTexture() = default;

void ColorMapTexture::upload()
{
    const auto presets = color_map_presets();
    const uint32_t width = lut_size + 1, height = static_cast<uint32_t>(presets.size());

    std::vector<std::array<uint8_t, 4>> texels;
    texels.reserve(size_t(width) * height);
    for (const ColorMap& map : presets)
    {
        const auto row = map.bake(lut_size);
        texels.insert(texels.end(), row.begin(), row.end());
        std::array<uint8_t, 4> nan{0, 0, 0, 255};
        for (int k = 0; k < 3; ++k)
        {
            nan[k] = static_cast<uint8_t>(std::clamp(map.nan_color[k], 0.0f, 1.0f) * 255.0f + 0.5f);
        }
        texels.push_back(nan);
    }

    m_image = Image(m_ctx, {width, height, VK_FORMAT_R8G8B8A8_UNORM,
                            VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT, VK_SAMPLE_COUNT_1_BIT,
                            VK_IMAGE_ASPECT_COLOR_BIT});

    const VkDeviceSize bytes = texels.size() * sizeof(texels[0]);
    Buffer staging(m_ctx, bytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                   VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
    staging.write(texels.data(), bytes);

    m_ctx.immediate_submit([&](VkCommandBuffer cb) {
        VkImageMemoryBarrier barrier{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
        barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        barrier.image = m_image.handle();
        barrier.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        barrier.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        barrier.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        barrier.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0,
                             nullptr, 1, &barrier);

        VkBufferImageCopy copy{};
        copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        copy.imageExtent = {width, height, 1};
        vkCmdCopyBufferToImage(cb, staging.handle(), m_image.handle(), VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &copy);

        barrier.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        barrier.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        barrier.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0, nullptr,
                             0, nullptr, 1, &barrier);
    });
}

} // namespace mesh_tools::viewer

#pragma once

#include <volk.h>

#include <cstdint>

namespace mesh_tools::viewer
{

class VulkanContext;

struct ImageDesc
{
    uint32_t width = 0;
    uint32_t height = 0;
    VkFormat format = VK_FORMAT_R8G8B8A8_UNORM;
    VkImageUsageFlags usage = 0;
    VkSampleCountFlagBits samples = VK_SAMPLE_COUNT_1_BIT;
    VkImageAspectFlags aspect = VK_IMAGE_ASPECT_COLOR_BIT;
    // Another format of the same size to read or write it as (Image::second_view()): UNORM and SRGB.
    VkFormat second_format = VK_FORMAT_UNDEFINED;
};

// A 2D device-local image with memory and a full image view. Move-only.
class Image
{
  public:
    Image() = default;
    Image(const VulkanContext& ctx, const ImageDesc& desc);
    ~Image();

    Image(Image&& other) noexcept;
    Image& operator=(Image&& other) noexcept;
    Image(const Image&) = delete;
    Image& operator=(const Image&) = delete;

    VkImage handle() const
    {
        return m_image;
    }
    VkImageView view() const
    {
        return m_view;
    }
    VkImageView second_view() const // null without ImageDesc::second_format
    {
        return m_second_view;
    }
    const ImageDesc& desc() const
    {
        return m_desc;
    }
    bool valid() const
    {
        return m_image != VK_NULL_HANDLE;
    }

  private:
    void destroy();

    VkDevice m_device = VK_NULL_HANDLE;
    VkImage m_image = VK_NULL_HANDLE;
    VkDeviceMemory m_memory = VK_NULL_HANDLE;
    VkImageView m_view = VK_NULL_HANDLE;
    VkImageView m_second_view = VK_NULL_HANDLE;
    ImageDesc m_desc;
};

} // namespace mesh_tools::viewer

#include "image.hpp"

#include "context.hpp"
#include "vk_check.hpp"

#include <utility>

namespace mesh_tools::viewer
{

Image::Image(const VulkanContext& ctx, const ImageDesc& desc) : m_device(ctx.device()), m_desc(desc)
{
    VkImageCreateInfo info{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
    info.imageType = VK_IMAGE_TYPE_2D;
    info.extent = {desc.width, desc.height, 1};
    info.mipLevels = 1;
    info.arrayLayers = 1;
    info.format = desc.format;
    info.tiling = VK_IMAGE_TILING_OPTIMAL;
    info.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    info.usage = desc.usage;
    info.samples = desc.samples;
    info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    VK_CHECK(vkCreateImage(m_device, &info, nullptr, &m_image));

    try
    {
        VkMemoryRequirements req;
        vkGetImageMemoryRequirements(m_device, m_image, &req);
        VkMemoryAllocateInfo alloc{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
        alloc.allocationSize = req.size;
        alloc.memoryTypeIndex = ctx.find_memory_type(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        VK_CHECK(vkAllocateMemory(m_device, &alloc, nullptr, &m_memory));
        VK_CHECK(vkBindImageMemory(m_device, m_image, m_memory, 0));

        VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
        view.image = m_image;
        view.viewType = VK_IMAGE_VIEW_TYPE_2D;
        view.format = desc.format;
        view.subresourceRange.aspectMask = desc.aspect;
        view.subresourceRange.levelCount = 1;
        view.subresourceRange.layerCount = 1;
        VK_CHECK(vkCreateImageView(m_device, &view, nullptr, &m_view));
    }
    catch (...)
    {
        destroy();
        throw;
    }
}

Image::~Image()
{
    destroy();
}

Image::Image(Image&& other) noexcept
    : m_device(std::exchange(other.m_device, VK_NULL_HANDLE)), m_image(std::exchange(other.m_image, VK_NULL_HANDLE)),
      m_memory(std::exchange(other.m_memory, VK_NULL_HANDLE)), m_view(std::exchange(other.m_view, VK_NULL_HANDLE)),
      m_desc(other.m_desc)
{
}

Image& Image::operator=(Image&& other) noexcept
{
    if (this != &other)
    {
        destroy();
        m_device = std::exchange(other.m_device, VK_NULL_HANDLE);
        m_image = std::exchange(other.m_image, VK_NULL_HANDLE);
        m_memory = std::exchange(other.m_memory, VK_NULL_HANDLE);
        m_view = std::exchange(other.m_view, VK_NULL_HANDLE);
        m_desc = other.m_desc;
    }
    return *this;
}

void Image::destroy()
{
    if (m_view)
    {
        vkDestroyImageView(m_device, m_view, nullptr);
    }
    if (m_image)
    {
        vkDestroyImage(m_device, m_image, nullptr);
    }
    if (m_memory)
    {
        vkFreeMemory(m_device, m_memory, nullptr);
    }
    m_view = VK_NULL_HANDLE;
    m_image = VK_NULL_HANDLE;
    m_memory = VK_NULL_HANDLE;
}

} // namespace mesh_tools::viewer

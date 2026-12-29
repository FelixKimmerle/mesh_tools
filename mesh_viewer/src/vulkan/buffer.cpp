#include "buffer.hpp"

#include "context.hpp"
#include "vk_check.hpp"

#include <cstring>
#include <stdexcept>
#include <utility>

namespace mesh_tools::viewer
{

Buffer::Buffer(const VulkanContext& ctx, VkDeviceSize size, VkBufferUsageFlags usage, VkMemoryPropertyFlags memory)
    : m_device(ctx.device()), m_size(size)
{
    VkBufferCreateInfo info{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    info.size = size;
    info.usage = usage;
    info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    VK_CHECK(vkCreateBuffer(m_device, &info, nullptr, &m_buffer));

    VkMemoryRequirements req;
    vkGetBufferMemoryRequirements(m_device, m_buffer, &req);
    VkMemoryAllocateInfo alloc{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    alloc.allocationSize = req.size;
    alloc.memoryTypeIndex = ctx.find_memory_type(req.memoryTypeBits, memory);
    try
    {
        VK_CHECK(vkAllocateMemory(m_device, &alloc, nullptr, &m_memory));
        VK_CHECK(vkBindBufferMemory(m_device, m_buffer, m_memory, 0));
    }
    catch (...)
    {
        destroy();
        throw;
    }
}

Buffer::~Buffer()
{
    destroy();
}

Buffer::Buffer(Buffer&& other) noexcept
    : m_device(std::exchange(other.m_device, VK_NULL_HANDLE)), m_buffer(std::exchange(other.m_buffer, VK_NULL_HANDLE)),
      m_memory(std::exchange(other.m_memory, VK_NULL_HANDLE)), m_size(std::exchange(other.m_size, 0))
{
}

Buffer& Buffer::operator=(Buffer&& other) noexcept
{
    if (this != &other)
    {
        destroy();
        m_device = std::exchange(other.m_device, VK_NULL_HANDLE);
        m_buffer = std::exchange(other.m_buffer, VK_NULL_HANDLE);
        m_memory = std::exchange(other.m_memory, VK_NULL_HANDLE);
        m_size = std::exchange(other.m_size, 0);
    }
    return *this;
}

void Buffer::destroy()
{
    if (m_buffer)
    {
        vkDestroyBuffer(m_device, m_buffer, nullptr);
    }
    if (m_memory)
    {
        vkFreeMemory(m_device, m_memory, nullptr);
    }
    m_buffer = VK_NULL_HANDLE;
    m_memory = VK_NULL_HANDLE;
    m_size = 0;
}

void Buffer::write(const void* data, VkDeviceSize size, VkDeviceSize offset)
{
    void* mapped = nullptr;
    VK_CHECK(vkMapMemory(m_device, m_memory, offset, size, 0, &mapped));
    std::memcpy(mapped, data, static_cast<size_t>(size));
    vkUnmapMemory(m_device, m_memory);
}

void Buffer::read(void* data, VkDeviceSize size, VkDeviceSize offset) const
{
    void* mapped = nullptr;
    VK_CHECK(vkMapMemory(m_device, m_memory, offset, size, 0, &mapped));
    std::memcpy(data, mapped, static_cast<size_t>(size));
    vkUnmapMemory(m_device, m_memory);
}

Buffer Buffer::create_device_local(const VulkanContext& ctx, const void* data, VkDeviceSize size,
                                   VkBufferUsageFlags usage)
{
    if (size == 0)
    {
        return {};
    }

    Buffer staging(ctx, size, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                   VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
    staging.write(data, size);

    Buffer buffer(ctx, size, usage | VK_BUFFER_USAGE_TRANSFER_DST_BIT, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    ctx.immediate_submit([&](VkCommandBuffer cb) {
        VkBufferCopy region{0, 0, size};
        vkCmdCopyBuffer(cb, staging.handle(), buffer.handle(), 1, &region);
    });
    return buffer;
}

Buffer Buffer::create_host_visible(const VulkanContext& ctx, VkDeviceSize size, VkBufferUsageFlags usage)
{
    constexpr VkMemoryPropertyFlags visible =
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    try
    {
        return Buffer(ctx, size, usage, visible | VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    }
    catch (const std::runtime_error&) // no such memory, or none left
    {
        return Buffer(ctx, size, usage, visible);
    }
}

Buffer Buffer::create_for_values(const VulkanContext& ctx, const void* data, VkDeviceSize size,
                                 VkBufferUsageFlags usage)
{
    if (size == 0)
    {
        return {};
    }
    try
    {
        Buffer buffer(ctx, size, usage,
                      VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT | VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                          VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
        buffer.write(data, size);
        return buffer;
    }
    catch (const std::runtime_error&) // no such memory, or (on some GPUs there is little of it) none left
    {
        return create_device_local(ctx, data, size, usage);
    }
}

} // namespace mesh_tools::viewer

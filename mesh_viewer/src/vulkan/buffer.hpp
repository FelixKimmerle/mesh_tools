#pragma once

#include <volk.h>

#include <span>

namespace mesh_tools::viewer
{

class VulkanContext;

// A VkBuffer with its own dedicated memory allocation. Move-only.
//
// (One allocation per buffer is fine for a handful of meshes. If the scene
// grows to many objects, swap the internals for VMA without touching callers.)
class Buffer
{
  public:
    Buffer() = default;
    Buffer(const VulkanContext& ctx, VkDeviceSize size, VkBufferUsageFlags usage, VkMemoryPropertyFlags memory);
    ~Buffer();

    Buffer(Buffer&& other) noexcept;
    Buffer& operator=(Buffer&& other) noexcept;
    Buffer(const Buffer&) = delete;
    Buffer& operator=(const Buffer&) = delete;

    // Creates a device-local buffer and fills it with `data` through a staging buffer.
    // `usage` gets VK_BUFFER_USAGE_TRANSFER_DST_BIT added automatically.
    static Buffer create_device_local(const VulkanContext& ctx, const void* data, VkDeviceSize size,
                                      VkBufferUsageFlags usage);

    template <typename T>
    static Buffer create_device_local(const VulkanContext& ctx, std::span<const T> data, VkBufferUsageFlags usage)
    {
        return create_device_local(ctx, data.data(), data.size_bytes(), usage);
    }

    // For values that change while things play: written directly, without waiting for the GPU, where its
    // memory allows it (else as create_device_local()).
    static Buffer create_for_values(const VulkanContext& ctx, const void* data, VkDeviceSize size,
                                    VkBufferUsageFlags usage);

    template <typename T>
    static Buffer create_for_values(const VulkanContext& ctx, std::span<const T> data, VkBufferUsageFlags usage)
    {
        return create_for_values(ctx, data.data(), data.size_bytes(), usage);
    }

    // For what the CPU writes anew for (almost) every picture: write() works, in the GPU's own memory if possible.
    static Buffer create_host_visible(const VulkanContext& ctx, VkDeviceSize size, VkBufferUsageFlags usage);

    // Copies `size` bytes into a host-visible buffer.
    void write(const void* data, VkDeviceSize size, VkDeviceSize offset = 0);
    // Copies `size` bytes out of a host-visible (coherent) buffer, e.g. after a GPU readback.
    void read(void* data, VkDeviceSize size, VkDeviceSize offset = 0) const;

    VkBuffer handle() const
    {
        return m_buffer;
    }
    VkDeviceSize size() const
    {
        return m_size;
    }
    bool valid() const
    {
        return m_buffer != VK_NULL_HANDLE;
    }

  private:
    void destroy();

    VkDevice m_device = VK_NULL_HANDLE;
    VkBuffer m_buffer = VK_NULL_HANDLE;
    VkDeviceMemory m_memory = VK_NULL_HANDLE;
    VkDeviceSize m_size = 0;
};

} // namespace mesh_tools::viewer

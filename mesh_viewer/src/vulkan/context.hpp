#pragma once

#include <volk.h>

#include <cstdint>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace mesh_tools::viewer
{

// Owns the core Vulkan objects shared by everything else:
// instance (+ optional validation messenger), physical / logical device,
// the graphics queue and a small command pool for one-shot uploads.
//
// Non-copyable, non-movable: other objects keep a reference to it.
class VulkanContext
{
  public:
    // The newest version used, not a requirement: drivers with 1.1 work, too. 1.2 is for the runtimes of
    // headsets, see create_device().
    static constexpr uint32_t api_version = VK_API_VERSION_1_2;

    // `instance_extensions`: extensions the windowing system needs (e.g. from SDL); none for
    // offscreen rendering only.
    // Validation layers are enabled in debug builds when they are installed.
    explicit VulkanContext(std::span<const char* const> instance_extensions);

    // The window surface extensions this Vulkan loader offers (VK_KHR_surface and the platform
    // ones: Wayland, Xlib, XCB, Win32, Metal), without opening a display: a context created with
    // them renders offscreen and can later present to a window (Python: images, then show()).
    // Empty if there are none (a headless loader).
    static std::vector<const char*> available_surface_extensions();
    ~VulkanContext();

    VulkanContext(const VulkanContext&) = delete;
    VulkanContext& operator=(const VulkanContext&) = delete;

    VkInstance instance() const
    {
        return m_instance;
    }
    VkPhysicalDevice physical_device() const
    {
        return m_physical_device;
    }
    VkDevice device() const
    {
        return m_device;
    }
    VkQueue queue() const
    {
        return m_queue;
    }
    uint32_t queue_family() const
    {
        return m_queue_family;
    }
    const VkAllocationCallbacks* allocator() const
    {
        return nullptr;
    }
    VkPipelineCache pipeline_cache() const
    {
        return VK_NULL_HANDLE;
    }
    const VkPhysicalDeviceProperties& properties() const
    {
        return m_properties;
    }
    // Optional device features that were available and got enabled.
    const VkPhysicalDeviceFeatures& enabled_features() const
    {
        return m_enabled_features;
    }

    // Enabled device extensions. Besides those needed here, all that the runtime of a headset may ask
    // for to share images with it are enabled if the device has them, so that a headset can be
    // connected at any time (the device cannot be changed later).
    bool has_device_extension(std::string_view name) const;

    // True if the device can present to a window (VK_KHR_swapchain enabled).
    bool swapchain_support() const
    {
        return m_swapchain_support;
    }

    // Index of a memory type matching `type_filter` with all `properties`. Throws if none.
    uint32_t find_memory_type(uint32_t type_filter, VkMemoryPropertyFlags properties) const;

    // Highest sample count <= `requested` supported for color and depth framebuffers.
    VkSampleCountFlagBits max_usable_samples(VkSampleCountFlagBits requested) const;

    // Records `record` into a temporary command buffer, submits it and waits
    // for completion. Meant for uploads and other rare setup work.
    // Note: resource replacement (meshes, viewports) intentionally uses synchronous `wait_idle()`
    // to keep ownership simple: it happens on user actions. What changes while things play (values of
    // time steps) must not hold up a headset: release_later() and Buffer::create_for_values().
    void immediate_submit(const std::function<void(VkCommandBuffer)>& record) const;

    void wait_idle() const;

    // Destroys `resource` when the GPU is done with everything submitted so far. Only for resources that
    // no command buffer uses that is still to be submitted. Main thread.
    template <typename T> void release_later(T resource) const
    {
        keep_until_done(std::make_shared<T>(std::move(resource)));
    }

  private:
    void keep_until_done(std::shared_ptr<void> resource) const;
    void create_instance(std::span<const char* const> instance_extensions);
    void select_physical_device();
    void create_device();
    void create_upload_resources();

    VkInstance m_instance = VK_NULL_HANDLE;
    VkDebugUtilsMessengerEXT m_debug_messenger = VK_NULL_HANDLE;
    VkPhysicalDevice m_physical_device = VK_NULL_HANDLE;
    VkPhysicalDeviceProperties m_properties{};
    VkPhysicalDeviceFeatures m_enabled_features{};
    std::vector<std::string> m_device_extensions;
    VkDevice m_device = VK_NULL_HANDLE;
    uint32_t m_queue_family = UINT32_MAX;
    VkQueue m_queue = VK_NULL_HANDLE;

    VkCommandPool m_upload_pool = VK_NULL_HANDLE;
    VkFence m_upload_fence = VK_NULL_HANDLE;
    struct Released
    {
        VkFence done = VK_NULL_HANDLE;
        std::shared_ptr<void> resource;
    };
    mutable std::vector<Released> m_released; // release_later()
    bool m_swapchain_support = false;
};

} // namespace mesh_tools::viewer

#include "context.hpp"

#include "app/viewer_log.hpp"
#include "vk_check.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace mesh_tools::viewer
{

namespace
{

#ifndef NDEBUG
constexpr bool want_validation = true;
#else
constexpr bool want_validation = false;
#endif

constexpr const char* validation_layer = "VK_LAYER_KHRONOS_validation";

bool has_extension(const std::vector<VkExtensionProperties>& available, const char* name)
{
    for (const auto& p : available)
    {
        if (std::strcmp(p.extensionName, name) == 0)
        {
            return true;
        }
    }
    return false;
}

bool has_layer(const char* name)
{
    uint32_t count = 0;
    vkEnumerateInstanceLayerProperties(&count, nullptr);
    std::vector<VkLayerProperties> layers(count);
    vkEnumerateInstanceLayerProperties(&count, layers.data());
    for (const auto& l : layers)
    {
        if (std::strcmp(l.layerName, name) == 0)
        {
            return true;
        }
    }
    return false;
}

VKAPI_ATTR VkBool32 VKAPI_CALL debug_callback(VkDebugUtilsMessageSeverityFlagBitsEXT severity,
                                              VkDebugUtilsMessageTypeFlagsEXT /*type*/,
                                              const VkDebugUtilsMessengerCallbackDataEXT* data, void* /*user*/)
{
    if (severity & VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT)
    {
        vulkan_log.error("{}", data->pMessage);
    }
    else
    {
        vulkan_log.warning("{}", data->pMessage);
    }
    return VK_FALSE;
}

} // namespace

std::vector<const char*> VulkanContext::available_surface_extensions()
{
    uint32_t count = 0;
    vkEnumerateInstanceExtensionProperties(nullptr, &count, nullptr);
    std::vector<VkExtensionProperties> available(count);
    vkEnumerateInstanceExtensionProperties(nullptr, &count, available.data());
    if (!has_extension(available, VK_KHR_SURFACE_EXTENSION_NAME))
    {
        return {};
    }
    std::vector<const char*> out = {VK_KHR_SURFACE_EXTENSION_NAME};
    for (const char* platform : {"VK_KHR_wayland_surface", "VK_KHR_xlib_surface", "VK_KHR_xcb_surface",
                                 "VK_KHR_win32_surface", "VK_EXT_metal_surface"})
    {
        if (has_extension(available, platform))
        {
            out.push_back(platform);
        }
    }
    return out.size() > 1 ? out : std::vector<const char*>{};
}

VulkanContext::VulkanContext(std::span<const char* const> instance_extensions)
{
    // a window: the windowing system asks for VK_KHR_surface (+ its platform surface)
    m_swapchain_support = std::any_of(instance_extensions.begin(), instance_extensions.end(), [](const char* e) {
        return std::string_view(e) == VK_KHR_SURFACE_EXTENSION_NAME;
    });
    create_instance(instance_extensions);
    select_physical_device();
    create_device();
    create_upload_resources();
}

VulkanContext::~VulkanContext()
{
    if (m_device)
    {
        vkDeviceWaitIdle(m_device);
        vkDestroyFence(m_device, m_upload_fence, allocator());
        vkDestroyCommandPool(m_device, m_upload_pool, allocator());
        vkDestroyDevice(m_device, allocator());
    }
    if (m_debug_messenger)
    {
        auto destroy = reinterpret_cast<PFN_vkDestroyDebugUtilsMessengerEXT>(
            vkGetInstanceProcAddr(m_instance, "vkDestroyDebugUtilsMessengerEXT"));
        if (destroy)
        {
            destroy(m_instance, m_debug_messenger, allocator());
        }
    }
    if (m_instance)
    {
        vkDestroyInstance(m_instance, allocator());
    }
}

void VulkanContext::create_instance(std::span<const char* const> instance_extensions)
{
    uint32_t count = 0;
    vkEnumerateInstanceExtensionProperties(nullptr, &count, nullptr);
    std::vector<VkExtensionProperties> available(count);
    VK_CHECK(vkEnumerateInstanceExtensionProperties(nullptr, &count, available.data()));

    std::vector<const char*> extensions(instance_extensions.begin(), instance_extensions.end());
    VkInstanceCreateInfo info{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};

    if (has_extension(available, VK_KHR_GET_PHYSICAL_DEVICE_PROPERTIES_2_EXTENSION_NAME))
    {
        extensions.push_back(VK_KHR_GET_PHYSICAL_DEVICE_PROPERTIES_2_EXTENSION_NAME);
    }
#ifdef VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME
    if (has_extension(available, VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME))
    {
        extensions.push_back(VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME);
        info.flags |= VK_INSTANCE_CREATE_ENUMERATE_PORTABILITY_BIT_KHR;
    }
#endif

    const bool validation =
        want_validation && has_layer(validation_layer) && has_extension(available, VK_EXT_DEBUG_UTILS_EXTENSION_NAME);
    if (validation)
    {
        info.enabledLayerCount = 1;
        info.ppEnabledLayerNames = &validation_layer;
        extensions.push_back(VK_EXT_DEBUG_UTILS_EXTENSION_NAME);
    }
    else if (want_validation)
    {
        vulkan_log.info("Validation layers requested but not installed; running without them.");
    }

    VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO};
    app.pApplicationName = "mesh_viewer";
    app.pEngineName = "mesh_tools";
    app.apiVersion = api_version;

    info.pApplicationInfo = &app;
    info.enabledExtensionCount = static_cast<uint32_t>(extensions.size());
    info.ppEnabledExtensionNames = extensions.data();
    VK_CHECK(vkCreateInstance(&info, allocator(), &m_instance));

    if (validation)
    {
        auto create = reinterpret_cast<PFN_vkCreateDebugUtilsMessengerEXT>(
            vkGetInstanceProcAddr(m_instance, "vkCreateDebugUtilsMessengerEXT"));
        VkDebugUtilsMessengerCreateInfoEXT dbg{VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT};
        dbg.messageSeverity =
            VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT | VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
        dbg.messageType = VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT | VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT |
                          VK_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT;
        dbg.pfnUserCallback = debug_callback;
        if (create)
        {
            VK_CHECK(create(m_instance, &dbg, allocator(), &m_debug_messenger));
        }
    }
}

void VulkanContext::select_physical_device()
{
    uint32_t count = 0;
    VK_CHECK(vkEnumeratePhysicalDevices(m_instance, &count, nullptr));
    std::vector<VkPhysicalDevice> devices(count);
    VK_CHECK(vkEnumeratePhysicalDevices(m_instance, &count, devices.data()));

    auto graphics_family = [](VkPhysicalDevice dev) -> uint32_t {
        uint32_t n = 0;
        vkGetPhysicalDeviceQueueFamilyProperties(dev, &n, nullptr);
        std::vector<VkQueueFamilyProperties> families(n);
        vkGetPhysicalDeviceQueueFamilyProperties(dev, &n, families.data());
        for (uint32_t i = 0; i < n; ++i)
        {
            if (families[i].queueFlags & VK_QUEUE_GRAPHICS_BIT)
            {
                return i;
            }
        }
        return UINT32_MAX;
    };

    // Prefer a discrete GPU, otherwise take the first usable one.
    for (int pass = 0; pass < 2 && !m_physical_device; ++pass)
    {
        for (VkPhysicalDevice dev : devices)
        {
            VkPhysicalDeviceProperties props;
            vkGetPhysicalDeviceProperties(dev, &props);
            if (pass == 0 && props.deviceType != VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU)
            {
                continue;
            }
            const uint32_t family = graphics_family(dev);
            if (family == UINT32_MAX)
            {
                continue;
            }
            m_physical_device = dev;
            m_queue_family = family;
            m_properties = props;
            break;
        }
    }
    if (!m_physical_device)
    {
        throw std::runtime_error("No Vulkan device with a graphics queue found.");
    }

    vulkan_log.info("Using device: {} (Vulkan {}.{}.{})", m_properties.deviceName,
                    VK_API_VERSION_MAJOR(m_properties.apiVersion), VK_API_VERSION_MINOR(m_properties.apiVersion),
                    VK_API_VERSION_PATCH(m_properties.apiVersion));
}

void VulkanContext::create_device()
{
    uint32_t count = 0;
    vkEnumerateDeviceExtensionProperties(m_physical_device, nullptr, &count, nullptr);
    std::vector<VkExtensionProperties> available(count);
    vkEnumerateDeviceExtensionProperties(m_physical_device, nullptr, &count, available.data());

    // Presentation (a window) needs the swapchain; offscreen rendering does not (no surface
    // extensions asked for, a GPU without a display, a headless driver).
    std::vector<const char*> extensions;
    m_swapchain_support = m_swapchain_support && has_extension(available, VK_KHR_SWAPCHAIN_EXTENSION_NAME);
    if (m_swapchain_support)
    {
        extensions.push_back(VK_KHR_SWAPCHAIN_EXTENSION_NAME);
    }
#ifdef VK_KHR_PORTABILITY_SUBSET_EXTENSION_NAME
    if (has_extension(available, VK_KHR_PORTABILITY_SUBSET_EXTENSION_NAME))
    {
        extensions.push_back(VK_KHR_PORTABILITY_SUBSET_EXTENSION_NAME);
    }
#endif

    // Optional features used by the mesh renderer (points > 1px, thick lines, wireframe).
    VkPhysicalDeviceFeatures supported{};
    vkGetPhysicalDeviceFeatures(m_physical_device, &supported);
    m_enabled_features.largePoints = supported.largePoints;
    m_enabled_features.wideLines = supported.wideLines;
    m_enabled_features.fillModeNonSolid = supported.fillModeNonSolid;

    const float priority = 1.0f;
    VkDeviceQueueCreateInfo queue_info{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
    queue_info.queueFamilyIndex = m_queue_family;
    queue_info.queueCount = 1;
    queue_info.pQueuePriorities = &priority;

    VkDeviceCreateInfo info{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
    info.queueCreateInfoCount = 1;
    info.pQueueCreateInfos = &queue_info;
    info.enabledExtensionCount = static_cast<uint32_t>(extensions.size());
    info.ppEnabledExtensionNames = extensions.data();
    info.pEnabledFeatures = &m_enabled_features;
    VK_CHECK(vkCreateDevice(m_physical_device, &info, allocator(), &m_device));
    vkGetDeviceQueue(m_device, m_queue_family, 0, &m_queue);
}

void VulkanContext::create_upload_resources()
{
    VkCommandPoolCreateInfo pool{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    pool.flags = VK_COMMAND_POOL_CREATE_TRANSIENT_BIT;
    pool.queueFamilyIndex = m_queue_family;
    VK_CHECK(vkCreateCommandPool(m_device, &pool, allocator(), &m_upload_pool));

    VkFenceCreateInfo fence{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    VK_CHECK(vkCreateFence(m_device, &fence, allocator(), &m_upload_fence));
}

uint32_t VulkanContext::find_memory_type(uint32_t type_filter, VkMemoryPropertyFlags properties) const
{
    VkPhysicalDeviceMemoryProperties mem;
    vkGetPhysicalDeviceMemoryProperties(m_physical_device, &mem);
    for (uint32_t i = 0; i < mem.memoryTypeCount; ++i)
    {
        if ((type_filter & (1u << i)) && (mem.memoryTypes[i].propertyFlags & properties) == properties)
        {
            return i;
        }
    }
    throw std::runtime_error("No suitable Vulkan memory type found.");
}

VkSampleCountFlagBits VulkanContext::max_usable_samples(VkSampleCountFlagBits requested) const
{
    const VkSampleCountFlags supported =
        m_properties.limits.framebufferColorSampleCounts & m_properties.limits.framebufferDepthSampleCounts;
    for (uint32_t s = requested; s > VK_SAMPLE_COUNT_1_BIT; s >>= 1)
    {
        if (supported & s)
        {
            return static_cast<VkSampleCountFlagBits>(s);
        }
    }
    return VK_SAMPLE_COUNT_1_BIT;
}

void VulkanContext::immediate_submit(const std::function<void(VkCommandBuffer)>& record) const
{
    VkCommandBufferAllocateInfo alloc{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    alloc.commandPool = m_upload_pool;
    alloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    alloc.commandBufferCount = 1;
    VkCommandBuffer cb = VK_NULL_HANDLE;
    VK_CHECK(vkAllocateCommandBuffers(m_device, &alloc, &cb));

    VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    VK_CHECK(vkBeginCommandBuffer(cb, &begin));
    record(cb);
    VK_CHECK(vkEndCommandBuffer(cb));

    VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    submit.commandBufferCount = 1;
    submit.pCommandBuffers = &cb;
    VK_CHECK(vkQueueSubmit(m_queue, 1, &submit, m_upload_fence));
    VK_CHECK(vkWaitForFences(m_device, 1, &m_upload_fence, VK_TRUE, UINT64_MAX));
    VK_CHECK(vkResetFences(m_device, 1, &m_upload_fence));
    vkFreeCommandBuffers(m_device, m_upload_pool, 1, &cb);
}

void VulkanContext::wait_idle() const
{
    VK_CHECK(vkDeviceWaitIdle(m_device));
}

} // namespace mesh_tools::viewer

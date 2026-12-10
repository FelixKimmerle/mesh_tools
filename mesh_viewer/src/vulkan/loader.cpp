#include "loader.hpp"

#include <cstdlib>
#include <mutex>
#include <stdexcept>

namespace mesh_tools::viewer
{

namespace
{
std::mutex g_mutex;
bool g_loaded = false;
std::string g_preferred;
bool g_preferred_set = false;

std::string type_name(VkPhysicalDeviceType t)
{
    switch (t)
    {
    case VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU:
        return "discrete";
    case VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU:
        return "integrated";
    case VK_PHYSICAL_DEVICE_TYPE_VIRTUAL_GPU:
        return "virtual";
    case VK_PHYSICAL_DEVICE_TYPE_CPU:
        return "cpu";
    default:
        return "other";
    }
}
} // namespace

std::string vulkan_install_hint()
{
#ifdef _WIN32
    return "Install or update the graphics driver (it brings vulkan-1.dll). Without a GPU, Mesa's "
           "lavapipe renders on the CPU: https://github.com/pal1000/mesa-dist-win (set VK_DRIVER_FILES "
           "to its lvp_icd.x86_64.json).";
#else
    return "Install the graphics driver with Vulkan support. Without a GPU (servers, remote notebooks), "
           "Mesa's lavapipe renders on the CPU: Debian / Ubuntu: apt install libvulkan1 mesa-vulkan-drivers; "
           "Fedora / RHEL: dnf install vulkan-loader mesa-vulkan-drivers.";
#endif
}

void load_vulkan()
{
    std::lock_guard lock(g_mutex);
    if (g_loaded)
    {
        return;
    }
    if (volkInitialize() != VK_SUCCESS)
    {
#ifdef _WIN32
        const char* lib = "vulkan-1.dll";
#else
        const char* lib = "libvulkan.so.1";
#endif
        throw std::runtime_error(std::string("Vulkan is not available: the Vulkan loader (") + lib +
                                 ") was not found. " + vulkan_install_hint());
    }
    g_loaded = true;
}

std::vector<VulkanDeviceInfo> list_vulkan_devices()
{
    try
    {
        load_vulkan();
    }
    catch (const std::exception&)
    {
        return {};
    }
    VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO};
    app.apiVersion = VK_API_VERSION_1_1;
    VkInstanceCreateInfo info{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
    info.pApplicationInfo = &app;
    VkInstance instance = VK_NULL_HANDLE;
    if (vkCreateInstance(&info, nullptr, &instance) != VK_SUCCESS)
    {
        return {};
    }
    // instance-level functions of this instance only (the global table belongs to the contexts)
    VolkInstanceTable table{};
    volkLoadInstanceTable(&table, instance);
    uint32_t count = 0;
    table.vkEnumeratePhysicalDevices(instance, &count, nullptr);
    std::vector<VkPhysicalDevice> devices(count);
    table.vkEnumeratePhysicalDevices(instance, &count, devices.data());
    std::vector<VulkanDeviceInfo> out;
    for (uint32_t i = 0; i < count; ++i)
    {
        VkPhysicalDeviceProperties props;
        table.vkGetPhysicalDeviceProperties(devices[i], &props);
        uint32_t n = 0;
        table.vkGetPhysicalDeviceQueueFamilyProperties(devices[i], &n, nullptr);
        std::vector<VkQueueFamilyProperties> families(n);
        table.vkGetPhysicalDeviceQueueFamilyProperties(devices[i], &n, families.data());
        bool graphics = false;
        for (const auto& f : families)
        {
            graphics = graphics || (f.queueFlags & VK_QUEUE_GRAPHICS_BIT);
        }
        out.push_back({i, props.deviceName, type_name(props.deviceType), props.apiVersion, graphics});
    }
    table.vkDestroyInstance(instance, nullptr);
    return out;
}

void set_preferred_vulkan_device(const std::string& device)
{
    std::lock_guard lock(g_mutex);
    g_preferred = device;
    g_preferred_set = true;
}

std::string preferred_vulkan_device()
{
    std::lock_guard lock(g_mutex);
    if (g_preferred_set)
    {
        return g_preferred;
    }
    const char* env = std::getenv("MESH_VIEWER_DEVICE");
    return env ? std::string(env) : std::string();
}

} // namespace mesh_tools::viewer

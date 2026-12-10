#pragma once

#include <volk.h>

#include <string>
#include <vector>

namespace mesh_tools::viewer
{

// The Vulkan loader is opened at run time (volk), not linked: programs and the Python module start
// without a Vulkan driver, and fail only where they need one, with a message saying what to install.

// Opens the loader (libvulkan.so.1 / vulkan-1.dll) once; throws std::runtime_error with
// installation hints when there is none. Thread-safe.
void load_vulkan();

// What to install for rendering when Vulkan or a device is missing (a GPU driver, or Mesa's lavapipe
// for rendering on the CPU), for this platform.
std::string vulkan_install_hint();

// A Vulkan device as the loader reports it.
struct VulkanDeviceInfo
{
    uint32_t index = 0; // in the order of vkEnumeratePhysicalDevices
    std::string name;
    std::string type; // "discrete", "integrated", "virtual", "cpu", "other"
    uint32_t api_version = 0;
    bool graphics = false; // has a graphics queue (needed)
};

// All devices (creates a temporary instance); empty without a loader or driver.
std::vector<VulkanDeviceInfo> list_vulkan_devices();

// The device to use, from now on (before the first context): an index of list_vulkan_devices() or a
// case-insensitive part of a device name ("nvidia", "llvmpipe"); empty: automatic (discrete GPU,
// then integrated, virtual, CPU). Without a call, the environment variable MESH_VIEWER_DEVICE.
void set_preferred_vulkan_device(const std::string& device);
std::string preferred_vulkan_device();

} // namespace mesh_tools::viewer

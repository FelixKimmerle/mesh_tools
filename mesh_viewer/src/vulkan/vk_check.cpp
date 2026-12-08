#include "vk_check.hpp"

#include "app/viewer_log.hpp"

#include <cstdio>
#include <cstdlib>
#include <format>
#include <stdexcept>

namespace mesh_tools::viewer
{

const char* vk_result_name(VkResult result)
{
    switch (result)
    {
    case VK_SUCCESS:
        return "VK_SUCCESS";
    case VK_NOT_READY:
        return "VK_NOT_READY";
    case VK_TIMEOUT:
        return "VK_TIMEOUT";
    case VK_INCOMPLETE:
        return "VK_INCOMPLETE";
    case VK_SUBOPTIMAL_KHR:
        return "VK_SUBOPTIMAL_KHR";
    case VK_ERROR_OUT_OF_HOST_MEMORY:
        return "VK_ERROR_OUT_OF_HOST_MEMORY";
    case VK_ERROR_OUT_OF_DEVICE_MEMORY:
        return "VK_ERROR_OUT_OF_DEVICE_MEMORY";
    case VK_ERROR_INITIALIZATION_FAILED:
        return "VK_ERROR_INITIALIZATION_FAILED";
    case VK_ERROR_DEVICE_LOST:
        return "VK_ERROR_DEVICE_LOST";
    case VK_ERROR_MEMORY_MAP_FAILED:
        return "VK_ERROR_MEMORY_MAP_FAILED";
    case VK_ERROR_LAYER_NOT_PRESENT:
        return "VK_ERROR_LAYER_NOT_PRESENT";
    case VK_ERROR_EXTENSION_NOT_PRESENT:
        return "VK_ERROR_EXTENSION_NOT_PRESENT";
    case VK_ERROR_FEATURE_NOT_PRESENT:
        return "VK_ERROR_FEATURE_NOT_PRESENT";
    case VK_ERROR_INCOMPATIBLE_DRIVER:
        return "VK_ERROR_INCOMPATIBLE_DRIVER";
    case VK_ERROR_SURFACE_LOST_KHR:
        return "VK_ERROR_SURFACE_LOST_KHR";
    case VK_ERROR_OUT_OF_DATE_KHR:
        return "VK_ERROR_OUT_OF_DATE_KHR";
    default:
        return "VK_ERROR_<other>";
    }
}

void vk_check(VkResult result, const char* expression, const char* file, int line)
{
    if (result >= 0)
    {
        return;
    }
    throw std::runtime_error(std::format("Vulkan error {} ({}) in '{}' at {}:{}", vk_result_name(result), int(result),
                                         expression, file, line));
}

void check_vk_result(VkResult result)
{
    if (result == VK_SUCCESS)
    {
        return;
    }
    if (result < 0)
    {
        vulkan_log.error("VkResult = {} ({})", int(result), vk_result_name(result));
        logging::Logger::instance().flush();
        std::abort();
    }
    vulkan_log.warning("VkResult = {} ({})", int(result), vk_result_name(result));
}

} // namespace mesh_tools::viewer

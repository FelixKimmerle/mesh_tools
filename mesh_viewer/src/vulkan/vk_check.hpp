#pragma once

#include <vulkan/vulkan.h>

namespace mesh_tools::viewer
{

// Throws std::runtime_error (with expression and location) if `result` is an error code.
void vk_check(VkResult result, const char* expression, const char* file, int line);

// C-style callback for ImGui_ImplVulkan_InitInfo::CheckVkResultFn: prints and aborts on errors.
void check_vk_result(VkResult result);

const char* vk_result_name(VkResult result);

} // namespace mesh_tools::viewer

#define VK_CHECK(expr) ::mesh_tools::viewer::vk_check((expr), #expr, __FILE__, __LINE__)

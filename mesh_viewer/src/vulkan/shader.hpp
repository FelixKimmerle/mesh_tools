#pragma once

#include <vulkan/vulkan.h>

#include <cstdint>
#include <filesystem>
#include <span>
#include <vector>

namespace mesh_tools::viewer
{

// Reads a compiled SPIR-V file. Throws std::runtime_error if missing or malformed.
std::vector<uint32_t> load_spirv(const std::filesystem::path& path);

// RAII wrapper for a VkShaderModule. Shader modules are only needed while a
// pipeline is created, so this is typically a short-lived local object.
class ShaderModule
{
  public:
    ShaderModule(VkDevice device, std::span<const uint32_t> code);
    ShaderModule(VkDevice device, const std::filesystem::path& spirv_path);
    ~ShaderModule();

    ShaderModule(const ShaderModule&) = delete;
    ShaderModule& operator=(const ShaderModule&) = delete;

    VkShaderModule handle() const
    {
        return m_module;
    }

  private:
    VkDevice m_device = VK_NULL_HANDLE;
    VkShaderModule m_module = VK_NULL_HANDLE;
};

} // namespace mesh_tools::viewer

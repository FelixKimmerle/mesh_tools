#include "shader.hpp"

#include "vk_check.hpp"

#include <fstream>
#include <stdexcept>

namespace mesh_tools::viewer
{

std::vector<uint32_t> load_spirv(const std::filesystem::path& path)
{
    std::ifstream file(path, std::ios::ate | std::ios::binary);
    if (!file)
    {
        throw std::runtime_error("Failed to open shader: " + path.string());
    }

    const auto size = static_cast<size_t>(file.tellg());
    if (size == 0 || size % sizeof(uint32_t) != 0)
    {
        throw std::runtime_error("Invalid SPIR-V file size: " + path.string());
    }

    std::vector<uint32_t> code(size / sizeof(uint32_t));
    file.seekg(0);
    file.read(reinterpret_cast<char*>(code.data()), static_cast<std::streamsize>(size));
    return code;
}

ShaderModule::ShaderModule(VkDevice device, std::span<const uint32_t> code) : m_device(device)
{
    VkShaderModuleCreateInfo info{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    info.codeSize = code.size_bytes();
    info.pCode = code.data();
    VK_CHECK(vkCreateShaderModule(m_device, &info, nullptr, &m_module));
}

ShaderModule::ShaderModule(VkDevice device, const std::filesystem::path& spirv_path)
    : ShaderModule(device, load_spirv(spirv_path))
{
}

ShaderModule::~ShaderModule()
{
    if (m_module)
    {
        vkDestroyShaderModule(m_device, m_module, nullptr);
    }
}

} // namespace mesh_tools::viewer

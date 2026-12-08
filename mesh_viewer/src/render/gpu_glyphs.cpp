#include "gpu_glyphs.hpp"

#include <vector>

namespace mesh_tools::viewer
{

GpuGlyphs::GpuGlyphs(const VulkanContext& ctx, const proc::GlyphSet& glyphs)
    : m_count(static_cast<uint32_t>(glyphs.size()))
{
    if (m_count == 0)
    {
        return;
    }
    std::vector<GlyphInstance> instances(m_count);
    for (uint32_t i = 0; i < m_count; ++i)
    {
        for (int k = 0; k < 3; ++k)
        {
            instances[i].position[k] = glyphs.positions[3 * i + k];
            instances[i].vector[k] = glyphs.vectors[3 * i + k];
        }
    }
    m_instances =
        Buffer::create_device_local(ctx, std::span<const GlyphInstance>(instances), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);
}

void GpuGlyphs::bind_instances(VkCommandBuffer cb) const
{
    const VkBuffer vb = m_instances.handle();
    const VkDeviceSize offset = 0;
    vkCmdBindVertexBuffers(cb, 1, 1, &vb, &offset);
}

} // namespace mesh_tools::viewer

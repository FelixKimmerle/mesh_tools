#pragma once

#include "core/filters/glyphs.hpp"
#include "vulkan/buffer.hpp"

#include <vulkan/vulkan.h>

#include <cstdint>

namespace mesh_tools::viewer
{

class VulkanContext;

// One glyph instance: anchor position and vector (glyph.vert, binding 1).
struct GlyphInstance
{
    float position[3];
    float vector[3];
};

// GPU instance buffer of a glyph set. The glyph shape (an arrow) is shared by
// all glyph sets and owned by the ViewportRenderer.
class GpuGlyphs
{
  public:
    GpuGlyphs(const VulkanContext& ctx, const proc::GlyphSet& glyphs);

    // Binds the instances as vertex binding 1.
    void bind_instances(VkCommandBuffer cb) const;
    uint32_t count() const
    {
        return m_count;
    }

  private:
    Buffer m_instances;
    uint32_t m_count = 0;
};

} // namespace mesh_tools::viewer

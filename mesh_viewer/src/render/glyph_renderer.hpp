#pragma once

#include "vulkan/buffer.hpp"
#include "vulkan/pipeline.hpp"

#include <Eigen/Dense>
#include <volk.h>

#include <array>
#include <cstdint>
#include <span>

namespace mesh_tools::viewer
{

class VulkanContext;
class GpuGlyphs;

// One glyph set to draw (arrows instanced at the anchors, see glyph.vert).
struct GlyphDrawItem
{
    const GpuGlyphs* glyphs = nullptr;
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
    float length_scale = 1.0f; // world length per unit magnitude, or the length itself if uniform_length
    bool uniform_length = false;
    float shaft_radius = 0.01f; // world units
    int color_map = -1;         // color map row (colored by magnitude); < 0: solid `color`
    float range_min = 0.0f;
    float range_max = 1.0f;
    std::array<float, 4> color = {1.0f, 1.0f, 1.0f, 1.0f};
    uint64_t object = 0; // the mesh the glyphs were made from, if any (ObjectId)
};

// Draws glyph sets: one arrow mesh (built once, see build_arrow()) instanced
// per glyph; glyph.vert orients and sizes each arrow from its vector. Part of
// the ViewportRenderer, drawn inside its render pass.
class GlyphRenderer
{
  public:
    GlyphRenderer(const VulkanContext& ctx, VkRenderPass pass, VkSampleCountFlagBits samples,
                  VkDescriptorSetLayout color_maps);

    // `light_world`: direction towards the (head)light; `color_maps`: ColorMapTexture::set().
    void record(VkCommandBuffer cb, const Eigen::Matrix4f& view_proj, const Eigen::Vector3f& light_world, bool lighting,
                VkDescriptorSet color_maps, std::span<const GlyphDrawItem> items) const;

  private:
    Pipeline m_pipeline;
    Buffer m_arrow_vertices;
    Buffer m_arrow_indices;
    uint32_t m_arrow_index_count = 0;
};

} // namespace mesh_tools::viewer

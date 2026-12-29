#include "glyph_renderer.hpp"

#include "gpu_glyphs.hpp"
#include "platform/paths.hpp"
#include "vulkan/context.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

namespace mesh_tools::viewer
{

namespace
{

// Must match the push_constant block in glyph.vert / glyph.frag.
struct GlyphPushConstants
{
    std::array<float, 16> place; // ToPicture::rows
    std::array<float, 4>
        light; // xyz: direction towards the light (model space), w: 0 no lighting, 1 headlight, 2 light in the room
    std::array<float, 4> color; // solid color
    std::array<float, 4> size;  // x: length scale, y: uniform length, z: shaft radius, w: color map row (< 0 solid)
    std::array<float, 4> range; // x: min, y: 1 / (max - min), z: ToPicture::depth_offset
};
static_assert(sizeof(GlyphPushConstants) <= 128);

// Vertex of the arrow template; glyph.vert turns the codes into the actual shape.
struct ArrowVertex
{
    float shape[3]; // xy: direction around the axis, z: 0 tail, 1 neck, 2 apex
    float kind[2];  // x: radius (0 axis, 1 shaft, 2 tip), y: normal (0 side, 1 cone, 2 back)
};

// Closed arrow: tail cap, shaft, back of the tip, cone (smooth normals per part).
void build_arrow(int segments, std::vector<ArrowVertex>& vertices, std::vector<uint32_t>& indices)
{
    auto ring = [&](float z, float radius, float normal, float angle_offset = 0.0f) {
        const uint32_t first = static_cast<uint32_t>(vertices.size());
        for (int i = 0; i < segments; ++i)
        {
            const float a = 2.0f * std::numbers::pi_v<float> * (float(i) + angle_offset) / float(segments);
            vertices.push_back({{std::cos(a), std::sin(a), z}, {radius, normal}});
        }
        return first;
    };
    auto quads = [&](uint32_t a, uint32_t b) {
        for (int i = 0; i < segments; ++i)
        {
            const uint32_t j = (i + 1) % segments;
            indices.insert(indices.end(), {a + i, a + j, b + j, a + i, b + j, b + i});
        }
    };
    // Tail cap (fan around the axis).
    const uint32_t tail_center = static_cast<uint32_t>(vertices.size());
    vertices.push_back({{0.0f, 0.0f, 0.0f}, {0.0f, 2.0f}});
    const uint32_t tail = ring(0.0f, 1.0f, 2.0f);
    for (int i = 0; i < segments; ++i)
    {
        indices.insert(indices.end(), {tail_center, tail + (i + 1) % segments, tail + uint32_t(i)});
    }
    // Shaft.
    quads(ring(0.0f, 1.0f, 0.0f), ring(1.0f, 1.0f, 0.0f));
    // Back of the tip (annulus from the shaft to the tip radius).
    quads(ring(1.0f, 1.0f, 2.0f), ring(1.0f, 2.0f, 2.0f));
    // Cone: one apex vertex per segment, so the normals stay smooth around the cone.
    const uint32_t base = ring(1.0f, 2.0f, 1.0f);
    const uint32_t apex = ring(2.0f, 0.0f, 1.0f, 0.5f);
    for (int i = 0; i < segments; ++i)
    {
        indices.insert(indices.end(), {base + uint32_t(i), base + (i + 1) % segments, apex + uint32_t(i)});
    }
}

} // namespace

GlyphRenderer::GlyphRenderer(const VulkanContext& ctx, VkRenderPass pass, VkSampleCountFlagBits samples,
                             VkDescriptorSetLayout color_maps)
{
    // Arrow template (binding 0) instanced per glyph (binding 1).
    const VertexInputLayout glyph_layout{{{0, sizeof(ArrowVertex), VK_VERTEX_INPUT_RATE_VERTEX},
                                          {1, sizeof(GlyphInstance), VK_VERTEX_INPUT_RATE_INSTANCE}},
                                         {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(ArrowVertex, shape)},
                                          {1, 0, VK_FORMAT_R32G32_SFLOAT, offsetof(ArrowVertex, kind)},
                                          {2, 1, VK_FORMAT_R32G32B32_SFLOAT, offsetof(GlyphInstance, position)},
                                          {3, 1, VK_FORMAT_R32G32B32_SFLOAT, offsetof(GlyphInstance, vector)}}};
    m_pipeline = PipelineBuilder(ctx)
                     .shaders(shader_path("glyph.vert.spv"), shader_path("glyph.frag.spv"))
                     .vertex_input(glyph_layout)
                     .topology(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST)
                     .depth(true, true, VK_COMPARE_OP_LESS_OR_EQUAL)
                     .samples(samples)
                     .push_constant_size(sizeof(GlyphPushConstants))
                     .descriptor_set_layout(color_maps)
                     .build(pass);
    std::vector<ArrowVertex> arrow_vertices;
    std::vector<uint32_t> arrow_indices;
    build_arrow(16, arrow_vertices, arrow_indices);
    m_arrow_vertices = Buffer::create_device_local(ctx, std::span<const ArrowVertex>(arrow_vertices),
                                                   VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);
    m_arrow_indices =
        Buffer::create_device_local(ctx, std::span<const uint32_t>(arrow_indices), VK_BUFFER_USAGE_INDEX_BUFFER_BIT);
    m_arrow_index_count = static_cast<uint32_t>(arrow_indices.size());
}

void GlyphRenderer::record(VkCommandBuffer cb, const Frustum& eye, const Light& light, bool lighting,
                           VkDescriptorSet color_maps, std::span<const GlyphDrawItem> items) const
{
    if (items.empty())
    {
        return;
    }
    m_pipeline.bind(cb);
    vkCmdBindDescriptorSets(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, m_pipeline.layout(), 0, 1, &color_maps, 0, nullptr);
    const VkBuffer vb = m_arrow_vertices.handle();
    const VkDeviceSize offset = 0;
    vkCmdBindVertexBuffers(cb, 0, 1, &vb, &offset);
    vkCmdBindIndexBuffer(cb, m_arrow_indices.handle(), 0, VK_INDEX_TYPE_UINT32);
    for (const auto& item : items)
    {
        if (!item.glyphs || item.glyphs->count() == 0)
        {
            continue;
        }
        GlyphPushConstants gp{};
        const ToPicture place = eye.to_picture(item.model);
        gp.place = place.rows;
        const Eigen::Vector3f l =
            (item.model.topLeftCorner<3, 3>().cast<float>().inverse() * light.towards).normalized();
        gp.light = {l.x(), l.y(), l.z(), !lighting ? 0.0f : light.in_room ? 2.0f : 1.0f};
        gp.color = item.color;
        gp.size = {item.length_scale, item.uniform_length ? 1.0f : 0.0f, item.shaft_radius, float(item.color_map)};
        const float span = item.range_max - item.range_min;
        gp.range = {item.range_min, span > 0.0f ? 1.0f / span : 0.0f, place.depth_offset, 0.0f};
        m_pipeline.push_constants(cb, gp);
        item.glyphs->bind_instances(cb);
        vkCmdDrawIndexed(cb, m_arrow_index_count, item.glyphs->count(), 0, 0, 0);
    }
}

} // namespace mesh_tools::viewer

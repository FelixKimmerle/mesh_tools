#include "viewport_renderer.hpp"

#include "gpu_mesh.hpp"
#include "platform/paths.hpp"
#include "vertex_formats.hpp"
#include "vulkan/context.hpp"

#include <algorithm>

namespace mesh_tools::viewer
{

namespace
{
// Nodes are pulled towards the camera by this fraction of their distance. Lines
// rasterized next to a node are at almost the same depth and would otherwise
// cover parts of the round node sprite; surfaces in front of a node are always
// much further away than 0.1 % of the viewing distance.
constexpr float node_pull_to_camera = 1e-3f;
} // namespace

ViewportRenderer::ViewportRenderer(const VulkanContext& ctx)
    : m_ctx(ctx), m_target(ctx), m_color_maps(ctx), m_selection(ctx, m_target.render_pass(), m_target.samples())
{
    const VkRenderPass pass = m_target.render_pass();
    const VkSampleCountFlagBits samples = m_target.samples();

    // Faces: pushed back slightly in depth so edges / nodes on top don't z-fight.
    m_surface_pipeline = PipelineBuilder(ctx)
                             .shaders(shader_path("surface.vert.spv"), shader_path("surface.frag.spv"))
                             .vertex_input(SurfaceVertex::layout_with_scalars())
                             .topology(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST)
                             .depth_bias(1.25f, 1.75f)
                             .samples(samples)
                             .push_constant_size(sizeof(DrawPushConstants))
                             .descriptor_set_layout(m_color_maps.set_layout())
                             .build(pass);

    m_edge_pipeline = PipelineBuilder(ctx)
                          .shaders(shader_path("edge.vert.spv"), shader_path("edge.frag.spv"))
                          .vertex_input(WireVertex::layout())
                          .topology(VK_PRIMITIVE_TOPOLOGY_LINE_LIST)
                          .depth(true, true, VK_COMPARE_OP_LESS_OR_EQUAL)
                          .dynamic_state(VK_DYNAMIC_STATE_LINE_WIDTH)
                          .samples(samples)
                          .push_constant_size(sizeof(DrawPushConstants))
                          .build(pass);

    m_node_pipeline = PipelineBuilder(ctx)
                          .shaders(shader_path("node.vert.spv"), shader_path("node.frag.spv"))
                          .vertex_input(WireVertex::layout())
                          .topology(VK_PRIMITIVE_TOPOLOGY_POINT_LIST)
                          .depth(true, true, VK_COMPARE_OP_LESS_OR_EQUAL)
                          .samples(samples)
                          .push_constant_size(sizeof(DrawPushConstants))
                          .build(pass);
}

float ViewportRenderer::max_line_width() const
{
    return m_ctx.enabled_features().wideLines ? m_ctx.properties().limits.lineWidthRange[1] : 1.0f;
}

void ViewportRenderer::resize(uint32_t width, uint32_t height)
{
    if (m_target.resize(width, height))
        m_selection.resize(width, height);
}

void ViewportRenderer::record(VkCommandBuffer cb, const Camera& camera, std::span<const DrawItem> items,
                              std::span<const HighlightItem> highlight, const RenderSettings& settings) const
{
    if (!m_target.valid())
        return;

    const Eigen::Matrix4f proj = camera.projection_matrix(m_target.aspect());
    const Eigen::Matrix4f view_proj = proj * camera.view_matrix();
    const float shrink = 1.0f - settings.explode_value();

    // The outline mask is a separate render pass, so it goes before the viewport pass.
    m_selection.record_mask(cb, view_proj, highlight, shrink);

    m_target.begin(cb, settings.background);
    const Eigen::Vector3f light_world = -camera.forward(); // headlight

    float point_size = 1.0f;
    if (m_ctx.enabled_features().largePoints)
    {
        const auto& range = m_ctx.properties().limits.pointSizeRange;
        point_size = std::clamp(settings.point_size, range[0], range[1]);
    }

    DrawPushConstants pc{};
    pc.params = {shrink, point_size, settings.lighting ? 1.0f : 0.0f, 0.0f};
    pc.depth = {proj(2, 3), 0.0f, 0.0f, 0.0f};

    auto set_object = [&](const DrawItem& item) {
        const Eigen::Matrix4f mvp = view_proj * item.model;
        std::copy_n(mvp.data(), 16, pc.mvp.begin()); // Eigen is column-major, like GLSL
        const Eigen::Matrix3f rot_scale = item.model.topLeftCorner<3, 3>();
        const Eigen::Vector3f light_model = (rot_scale.inverse() * light_world).normalized();
        pc.light_dir = {light_model.x(), light_model.y(), light_model.z(), 0.0f};
    };

    if (settings.show_surface)
    {
        m_surface_pipeline.bind(cb);
        const VkDescriptorSet set = m_color_maps.set();
        vkCmdBindDescriptorSets(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, m_surface_pipeline.layout(), 0, 1, &set, 0,
                                nullptr);
        for (const auto& item : items)
        {
            set_object(item);
            pc.params[3] = float(item.color_map);
            const float span = item.range_max - item.range_min;
            pc.depth[2] = item.range_min;
            pc.depth[3] = span > 0.0f ? 1.0f / span : 0.0f;
            m_surface_pipeline.push_constants(cb, pc);
            item.mesh->draw_surface(cb, item.visible_blocks);
        }
        pc.params[3] = -1.0f;
        pc.depth[2] = pc.depth[3] = 0.0f;
    }

    if (settings.show_edges)
    {
        m_edge_pipeline.bind(cb);
        vkCmdSetLineWidth(cb, std::clamp(settings.edge_width, 1.0f, max_line_width()));
        // Without a surface, edges are a wireframe on the background and need a contrasting color.
        pc.color = settings.show_surface ? settings.edge_color : settings.wireframe_color;
        for (const auto& item : items)
        {
            set_object(item);
            m_edge_pipeline.push_constants(cb, pc);
            item.mesh->draw_edges(cb, item.visible_blocks);
        }
    }

    if (settings.show_nodes)
    {
        m_node_pipeline.bind(cb);
        pc.color = settings.node_color;
        pc.depth[1] = node_pull_to_camera; // nodes win against the edges ending in them
        for (const auto& item : items)
        {
            set_object(item);
            m_node_pipeline.push_constants(cb, pc);
            item.mesh->draw_nodes(cb, item.visible_blocks);
        }
    }

    m_selection.record_overlay(cb, view_proj, highlight, shrink, settings.highlight);

    m_target.end(cb);
}

} // namespace mesh_tools::viewer

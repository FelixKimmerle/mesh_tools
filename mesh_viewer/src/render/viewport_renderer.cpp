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

ViewportRenderer::ViewportRenderer(const VulkanContext& ctx, VkSampleCountFlagBits samples)
    : m_ctx(ctx), m_target(ctx, RenderTargetDesc{.samples = samples}), m_color_maps(ctx), m_cell_layout(ctx),
      m_selection(ctx, m_target.render_pass(), m_target.samples()),
      m_glyphs(ctx, m_target.render_pass(), m_target.samples(), m_color_maps.set_layout()), m_timer(ctx)
{
    const VkRenderPass pass = m_target.render_pass();
    samples = m_target.samples();

    // Faces: pushed back slightly in depth so edges / nodes on top don't z-fight.
    auto surface_builder = [&](bool cells) {
        PipelineBuilder b(ctx);
        b.topology(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST)
            .depth_bias(1.25f, 1.75f)
            .samples(samples)
            .push_constant_size(sizeof(DrawPushConstants))
            .descriptor_set_layout(m_color_maps.set_layout());
        if (cells)
        {
            b.shaders(shader_path("cell_surface.vert.spv"), shader_path("cell_surface.frag.spv"))
                .descriptor_set_layout(m_cell_layout.handle());
        }
        else
        {
            b.shaders(shader_path("surface.vert.spv"), shader_path("surface.frag.spv"))
                .vertex_input(surface_vertex_layout_with_scalars());
        }
        return b;
    };
    m_surface_pipeline = surface_builder(false).build(pass);
    m_cell_surface_pipeline = surface_builder(true).build(pass);
    // Transparent: blended, depth tested but not written, so every layer shows
    // (unsorted; with one color the result does not depend on the draw order).
    m_surface_blend_pipeline =
        surface_builder(false).alpha_blending(true).depth(true, false, VK_COMPARE_OP_LESS_OR_EQUAL).build(pass);
    m_cell_surface_blend_pipeline =
        surface_builder(true).alpha_blending(true).depth(true, false, VK_COMPARE_OP_LESS_OR_EQUAL).build(pass);

    auto edge_builder = [&] {
        PipelineBuilder b(ctx);
        b.topology(VK_PRIMITIVE_TOPOLOGY_LINE_LIST)
            .alpha_blending(true) // fading out when short
            .depth(true, true, VK_COMPARE_OP_LESS_OR_EQUAL)
            .dynamic_state(VK_DYNAMIC_STATE_LINE_WIDTH)
            .samples(samples)
            .push_constant_size(sizeof(DrawPushConstants));
        return b;
    };
    m_edge_pipeline = edge_builder()
                          .shaders(shader_path("edge.vert.spv"), shader_path("edge.frag.spv"))
                          .vertex_input(edge_vertex_layout())
                          .build(pass);
    m_cell_edge_pipeline = edge_builder()
                               .shaders(shader_path("cell_edge.vert.spv"), shader_path("edge.frag.spv"))
                               .descriptor_set_layout(m_cell_layout.handle())
                               .build(pass);

    auto node_builder = [&] {
        PipelineBuilder b(ctx);
        b.topology(VK_PRIMITIVE_TOPOLOGY_POINT_LIST)
            .alpha_blending(true) // fading out when small
            .depth(true, true, VK_COMPARE_OP_LESS_OR_EQUAL)
            .samples(samples)
            .push_constant_size(sizeof(DrawPushConstants));
        return b;
    };
    m_node_pipeline = node_builder()
                          .shaders(shader_path("node.vert.spv"), shader_path("node.frag.spv"))
                          .vertex_input(wire_vertex_layout())
                          .build(pass);
    m_cell_node_pipeline = node_builder()
                               .shaders(shader_path("cell_node.vert.spv"), shader_path("node.frag.spv"))
                               .descriptor_set_layout(m_cell_layout.handle())
                               .build(pass);
}

float ViewportRenderer::max_line_width() const
{
    return m_ctx.enabled_features().wideLines ? m_ctx.properties().limits.lineWidthRange[1] : 1.0f;
}

void ViewportRenderer::resize(uint32_t width, uint32_t height)
{
    if (m_target.resize(width, height))
    {
        m_selection.resize(width, height);
    }
}

void ViewportRenderer::record(VkCommandBuffer cb, const Camera& camera, std::span<const DrawItem> items,
                              std::span<const GlyphDrawItem> glyphs, std::span<const HighlightItem> highlight,
                              const RenderSettings& settings, std::span<const MarkItem> marks) const
{
    if (!m_target.valid())
    {
        return;
    }

    const Eigen::Matrix4f proj = camera.projection_matrix(m_target.aspect());
    const Eigen::Matrix4f view_proj = proj * camera.view_matrix();
    const float shrink = 1.0f - settings.explode_value();

    m_timer.begin(cb);
    // The outline mask is a separate render pass, so it goes before the viewport pass.
    m_selection.record_mask(cb, view_proj, highlight, shrink);
    if (!highlight.empty())
    {
        m_timer.mark(cb, "selection mask");
    }

    // Premultiplied alpha: a transparent background (images for papers) stays correct where
    // edges and outlines blend over it. Opaque backgrounds are unchanged.
    const auto& bg = settings.background;
    m_target.begin(cb, {bg[0] * bg[3], bg[1] * bg[3], bg[2] * bg[3], bg[3]});
    m_timer.mark(cb, "clear");
    const Eigen::Vector3f light_world = -camera.forward(); // headlight

    float node_max_size = 1.0f;
    if (m_ctx.enabled_features().largePoints)
    {
        const auto& range = m_ctx.properties().limits.pointSizeRange;
        node_max_size = std::clamp(settings.node_max_size, range[0], range[1]);
    }

    DrawPushConstants pc{};
    // z: lighting (1) + back-face tint (2), see surface.frag
    pc.params = {shrink, node_max_size, (settings.lighting ? 1.0f : 0.0f) + (settings.tint_back_faces ? 2.0f : 0.0f),
                 0.0f};
    pc.depth = {proj(2, 3), 0.0f, 0.0f, 0.0f};

    auto set_object = [&](const DrawItem& item) {
        const Eigen::Matrix4f mvp = view_proj * item.model;
        std::copy_n(mvp.data(), 16, pc.mvp.begin()); // Eigen is column-major, like GLSL
        const Eigen::Matrix3f rot_scale = item.model.topLeftCorner<3, 3>();
        const Eigen::Vector3f light_model = (rot_scale.inverse() * light_world).normalized();
        pc.light_dir = {light_model.x(), light_model.y(), light_model.z(), 0.0f};
    };

    const float opacity = std::clamp(settings.surface_opacity, 0.0f, 1.0f);
    const bool transparent = opacity < 1.0f;

    // Explicit meshes and per-cell geometry use different pipelines: bind on change only.
    const Pipeline* bound = nullptr;
    auto bind = [&](const Pipeline& p) {
        if (bound == &p)
        {
            return;
        }
        p.bind(cb);
        bound = &p;
    };

    auto draw_surfaces = [&] {
        bound = nullptr; // other renderers (glyphs) may have bound their pipelines in between
        const Pipeline& surface = transparent ? m_surface_blend_pipeline : m_surface_pipeline;
        const Pipeline& cell_surface = transparent ? m_cell_surface_blend_pipeline : m_cell_surface_pipeline;
        const VkDescriptorSet set = m_color_maps.set();
        pc.color = settings.surface_color;
        // pixel size at eye depth 1 (surface_shading.glsl: back faces pushed back)
        pc.depth[1] = 2.0f / (std::abs(proj(1, 1)) * static_cast<float>(m_target.extent().height));
        for (const auto& item : items)
        {
            const Pipeline& p = item.cells ? cell_surface : surface;
            if (bound != &p)
            {
                bind(p);
                vkCmdBindDescriptorSets(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout(), 0, 1, &set, 0, nullptr);
            }
            set_object(item);
            pc.params[3] = float(item.color_map);
            const float span = item.range_max - item.range_min;
            pc.depth[2] = item.range_min;
            pc.depth[3] = span > 0.0f ? 1.0f / span : 0.0f;
            pc.light_dir[3] = opacity;
            p.push_constants(cb, pc);
            if (item.cells)
            {
                item.cells->draw_surface(cb, p.layout(), 1, item.visible_blocks);
            }
            else if (item.mesh)
            {
                item.mesh->draw_surface(cb, item.visible_blocks);
            }
        }
        pc.params[3] = float(DrawItem::solid_color);
        pc.depth[2] = pc.depth[3] = 0.0f;
    };

    auto draw_edges = [&] {
        bound = nullptr;
        // Without a surface, edges are a wireframe on the background and need a contrasting color.
        pc.color = settings.show_surface ? settings.edge_color : settings.wireframe_color;
        pc.depth[1] = 0.0f;
        // Without a surface the edges are all there is to see: no fading then.
        pc.params[1] = settings.show_surface ? std::max(settings.edge_min_length, 0.0f) : 0.0f;
        pc.depth[2] = 0.5f * static_cast<float>(m_target.extent().width);
        pc.depth[3] = 0.5f * static_cast<float>(m_target.extent().height);
        for (const auto& item : items)
        {
            const Pipeline& p = item.cells ? m_cell_edge_pipeline : m_edge_pipeline;
            if (bound != &p)
            {
                bind(p);
                vkCmdSetLineWidth(cb, std::clamp(settings.edge_width, 1.0f, max_line_width()));
            }
            set_object(item);
            p.push_constants(cb, pc);
            if (item.cells)
            {
                item.cells->draw_edges(cb, p.layout(), 0, item.visible_blocks);
            }
            else if (item.mesh)
            {
                item.mesh->draw_edges(cb, item.visible_blocks);
            }
        }
    };

    auto draw_nodes = [&] {
        bound = nullptr;
        pc.params[1] = node_max_size;
        pc.color = settings.node_color;
        pc.depth[1] = node_pull_to_camera; // nodes win against the edges ending in them
        // Pixel diameter = world diameter * proj(1,1) * height / 2 / eye depth (= clip w);
        // the shader divides depth.z by clip w.
        const float px_per_world_at_depth_1 =
            std::abs(proj(1, 1)) * 0.5f * static_cast<float>(m_target.extent().height);
        pc.depth[3] = settings.node_min_size;
        // Exploded view: every cell draws its own copy of its nodes (~20x as many on tet meshes)
        // and the edges shrink, so the nodes shrink twice: ~half size at the default gap.
        const float explode_factor = shrink * shrink;
        for (const auto& item : items)
        {
            set_object(item);
            const float model_scale = item.model.topLeftCorner<3, 3>().col(0).norm();
            const float edge = item.faces ? item.faces->mean_edge_length() * model_scale : 0.0f;
            // No edge length (e.g. a point cloud): fixed size, like before.
            pc.depth[2] = edge > 0.0f ? settings.node_scale * explode_factor * edge * px_per_world_at_depth_1 : 0.0f;
            const Pipeline& p = item.cells ? m_cell_node_pipeline : m_node_pipeline;
            bind(p);
            p.push_constants(cb, pc);
            if (item.cells)
            {
                item.cells->draw_nodes(cb, p.layout(), 0, item.visible_blocks);
            }
            else if (item.mesh)
            {
                item.mesh->draw_nodes(cb, item.visible_blocks);
            }
        }
    };

    // Marked edges / nodes: their own color and size, at the true geometry (no shrink), pulled
    // towards the camera so they win against the mesh's own edges and nodes there.
    auto draw_marks = [&] {
        bound = nullptr;
        for (const MarkItem& m : marks)
        {
            DrawPushConstants mp = pc;
            const Eigen::Matrix4f mvp = view_proj * m.model;
            std::copy_n(mvp.data(), 16, mp.mvp.begin());
            mp.color = m.color;
            mp.params[0] = 1.0f; // no shrink (centers are the positions anyway)
            const Pipeline& p = m.edges ? m_edge_pipeline : m_node_pipeline;
            bind(p);
            if (m.edges)
            {
                mp.params[1] = 0.0f; // no fading
                mp.depth[1] = node_pull_to_camera;
                mp.depth[2] = 0.5f * static_cast<float>(m_target.extent().width);
                mp.depth[3] = 0.5f * static_cast<float>(m_target.extent().height);
                vkCmdSetLineWidth(cb, std::clamp(m.size > 0.0f ? m.size : 3.0f, 1.0f, max_line_width()));
            }
            else
            {
                mp.params[1] = m.size > 0.0f ? m.size : 10.0f; // fixed pixel diameter
                mp.depth[1] = node_pull_to_camera;
                mp.depth[2] = 0.0f;
                mp.depth[3] = 0.0f;
            }
            p.push_constants(cb, mp);
            const VkBuffer vb = m.vertices->handle();
            const VkDeviceSize offset = 0;
            vkCmdBindVertexBuffers(cb, 0, 1, &vb, &offset);
            vkCmdDraw(cb, m.count, 1, 0, 0);
        }
    };

    // Opaque surfaces first (they fill the depth buffer edges / nodes are tested against).
    // Transparent surfaces last, over the opaque edges / nodes: every surface layer in
    // front of an edge dims it, which keeps the depth order readable.
    if (settings.show_surface && !transparent)
    {
        draw_surfaces();
        m_timer.mark(cb, "surfaces");
    }
    if (settings.show_edges)
    {
        draw_edges();
        m_timer.mark(cb, "edges");
    }
    if (settings.show_nodes)
    {
        draw_nodes();
        m_timer.mark(cb, "nodes");
    }
    if (!marks.empty())
    {
        draw_marks();
        m_timer.mark(cb, "marks");
    }
    if (!glyphs.empty())
    {
        m_glyphs.record(cb, view_proj, light_world, settings.lighting, m_color_maps.set(), glyphs);
        m_timer.mark(cb, "glyphs");
    }
    if (settings.show_surface && transparent)
    {
        draw_surfaces();
        m_timer.mark(cb, "surfaces (transparent)");
    }

    if (!highlight.empty())
    {
        m_selection.record_overlay(cb, view_proj, highlight, shrink, settings.highlight);
        m_timer.mark(cb, "selection overlay");
    }

    m_target.end(cb);
    m_timer.mark(cb, "resolve");
}

} // namespace mesh_tools::viewer

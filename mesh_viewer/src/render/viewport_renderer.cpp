#include "viewport_renderer.hpp"

#include "gpu_mesh.hpp"
#include "platform/paths.hpp"
#include "vertex_formats.hpp"
#include "vulkan/context.hpp"

#include <algorithm>
#include <utility>

namespace mesh_tools::viewer
{

namespace
{
// Nodes are pulled towards the camera by this fraction of their distance. Lines
// rasterized next to a node are at almost the same depth and would otherwise
// cover parts of the round node sprite; surfaces in front of a node are always
// much further away than 0.1 % of the viewing distance.
constexpr float node_pull_to_camera = 1e-3f;

void set_object_transform(DrawPushConstants& pc, const Eigen::Matrix4f& view_proj, const Eigen::Vector3f& light_world,
                          const Eigen::Matrix4f& model)
{
    const Eigen::Matrix4f mvp = view_proj * model;
    std::copy_n(mvp.data(), 16, pc.mvp.begin()); // Eigen is column-major, like GLSL
    const Eigen::Matrix3f rot_scale = model.topLeftCorner<3, 3>();
    const Eigen::Vector3f light_model = (rot_scale.inverse() * light_world).normalized();
    pc.light_dir = {light_model.x(), light_model.y(), light_model.z(), pc.light_dir[3]};
}

} // namespace

ViewportRenderer::ViewportRenderer(const VulkanContext& ctx, VkSampleCountFlagBits samples)
    : m_ctx(ctx), m_target(ctx, RenderTargetDesc{.samples = samples}), m_color_maps(ctx), m_cell_layout(ctx),
      m_selection(ctx, m_target.render_pass(), m_target.samples()),
      m_glyphs(ctx, m_target.render_pass(), m_target.samples(), m_color_maps.set_layout()),
      m_room(ctx, m_target.render_pass(), m_target.samples(), m_color_maps.set_layout()), m_timer(ctx)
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
    // The soft edges hide nothing: no depth written, drawn after everything opaque.
    const auto line_pipeline = [&](VkCompareOp compare) {
        return PipelineBuilder(ctx)
            .topology(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST)
            .alpha_blending(true)
            .depth(true, false, compare)
            .samples(samples)
            .push_constant_size(sizeof(DrawPushConstants))
            .shaders(shader_path("line.vert.spv"), shader_path("line.frag.spv"))
            .vertex_input(line_vertex_layout())
            .build(pass);
    };
    m_line_pipeline = line_pipeline(VK_COMPARE_OP_LESS_OR_EQUAL);
    m_overlay_pipeline = line_pipeline(VK_COMPARE_OP_ALWAYS);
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

void ViewportRenderer::record_surfaces(VkCommandBuffer cb, const FrameContext& frame, std::span<const DrawItem> items,
                                       const RenderSettings& settings) const
{
    const Pipeline& surface = frame.transparent ? m_surface_blend_pipeline : m_surface_pipeline;
    const Pipeline& cell_surface = frame.transparent ? m_cell_surface_blend_pipeline : m_cell_surface_pipeline;
    const VkDescriptorSet color_maps_set = m_color_maps.set();

    DrawPushConstants pc{};
    pc.light_dir[3] = frame.opacity;
    pc.params[0] = frame.shrink;
    // Bit flags: 1 = lighting, 2 = back-face tint (see surface.frag).
    pc.params[2] = (settings.lighting ? 1.0f : 0.0f) + (settings.tint_back_faces ? 2.0f : 0.0f);
    pc.depth[0] = frame.proj(2, 3);
    // Pixel size at eye depth 1 (surface_shading.glsl: back faces pushed back).
    pc.depth[1] = 2.0f / (std::abs(frame.proj(1, 1)) * static_cast<float>(m_target.extent().height));

    const Pipeline* bound = nullptr;
    for (const auto& item : items)
    {
        const Pipeline& p = item.cells ? cell_surface : surface;
        if (bound != &p)
        {
            p.bind(cb);
            bound = &p;
            vkCmdBindDescriptorSets(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout(), 0, 1, &color_maps_set, 0, nullptr);
        }
        set_object_transform(pc, frame.view_proj, frame.light_world, item.model);
        pc.color = item.color.value_or(settings.surface_color);
        pc.params[3] = float(item.color_map);
        const float span = item.range_max - item.range_min;
        pc.depth[2] = item.range_min;
        pc.depth[3] = span > 0.0f ? 1.0f / span : 0.0f;
        p.push_constants(cb, pc);
        if (item.cells)
        {
            item.cells->draw_surface(cb, p.layout(), 1, item.visible_blocks, item.cell_descriptor);
        }
        else if (item.mesh)
        {
            item.mesh->draw_surface(cb, item.visible_blocks, item.surface_scalars);
        }
    }
}

void ViewportRenderer::record_edges(VkCommandBuffer cb, const FrameContext& frame, std::span<const DrawItem> items,
                                    const RenderSettings& settings) const
{
    DrawPushConstants pc{};
    // Without a surface, edges are a wireframe on the background and need a contrasting color.
    pc.color = settings.show_surface ? settings.edge_color : settings.wireframe_color;
    pc.params[0] = frame.shrink;
    // Without a surface the edges are all there is to see: no fading then.
    pc.params[1] = settings.show_surface ? std::max(settings.edge_min_length, 0.0f) : 0.0f;
    pc.depth[0] = frame.proj(2, 3);
    pc.depth[2] = 0.5f * static_cast<float>(m_target.extent().width);
    pc.depth[3] = 0.5f * static_cast<float>(m_target.extent().height);

    const float line_w = std::clamp(settings.edge_width, 1.0f, max_line_width());
    pc.params[2] = line_w; // dense edges: opacity as for a thinner line (edge_fade.glsl)
    const Pipeline* bound = nullptr;
    for (const auto& item : items)
    {
        const Pipeline& p = item.cells ? m_cell_edge_pipeline : m_edge_pipeline;
        if (bound != &p)
        {
            p.bind(cb);
            bound = &p;
            vkCmdSetLineWidth(cb, line_w);
        }
        set_object_transform(pc, frame.view_proj, frame.light_world, item.model);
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
}

void ViewportRenderer::record_nodes(VkCommandBuffer cb, const FrameContext& frame, std::span<const DrawItem> items,
                                    const RenderSettings& settings) const
{
    DrawPushConstants pc{};
    pc.color = settings.node_color;
    pc.params[0] = frame.shrink;
    pc.params[1] = frame.node_max_size;
    pc.depth[0] = frame.proj(2, 3);
    pc.depth[1] = node_pull_to_camera; // nodes win against the edges ending in them
    pc.depth[3] = settings.node_min_size;

    // Pixel diameter = world diameter * proj(1,1) * height / 2 / eye depth (= clip w).
    const float px_per_world_at_depth_1 =
        std::abs(frame.proj(1, 1)) * 0.5f * static_cast<float>(m_target.extent().height);
    // Exploded view: every cell draws its own copy of its nodes (~20x as many on tet meshes)
    // and the edges shrink, so the nodes shrink twice: ~half size at the default gap.
    const float explode_factor = frame.shrink * frame.shrink;

    const Pipeline* bound = nullptr;
    for (const auto& item : items)
    {
        set_object_transform(pc, frame.view_proj, frame.light_world, item.model);
        const float model_scale = item.model.topLeftCorner<3, 3>().col(0).norm();
        // The shader multiplies by the node's element size (model space, node_sprite.glsl).
        // No edges at all (e.g. a point cloud): fixed size.
        const bool has_edges = item.faces && item.faces->mean_edge_length() > 0.0f;
        pc.depth[2] = has_edges ? settings.node_scale * explode_factor * model_scale * px_per_world_at_depth_1 : 0.0f;
        const Pipeline& p = item.cells ? m_cell_node_pipeline : m_node_pipeline;
        if (bound != &p)
        {
            p.bind(cb);
            bound = &p;
        }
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
}

void ViewportRenderer::record_marks(VkCommandBuffer cb, const FrameContext& frame,
                                    std::span<const MarkItem> marks) const
{
    // Marked edges / nodes: their own color and size, at the true geometry (no shrink), pulled
    // towards the camera so they win against the mesh's own edges and nodes there.
    const Pipeline* bound = nullptr;
    for (const MarkItem& m : marks)
    {
        if (m.smooth)
        {
            continue; // record_smooth_lines()
        }
        DrawPushConstants mp{};
        const Eigen::Matrix4f mvp = frame.view_proj * m.model;
        std::copy_n(mvp.data(), 16, mp.mvp.begin());
        mp.color = m.color;
        mp.params[0] = 1.0f; // no shrink (centers are the positions anyway)
        mp.depth[0] = frame.proj(2, 3);
        mp.depth[1] = node_pull_to_camera;

        const Pipeline& p = m.edges ? m_edge_pipeline : m_node_pipeline;
        if (bound != &p)
        {
            p.bind(cb);
            bound = &p;
        }
        if (m.edges)
        {
            mp.params[1] = 0.0f; // no fading
            mp.depth[2] = 0.5f * static_cast<float>(m_target.extent().width);
            mp.depth[3] = 0.5f * static_cast<float>(m_target.extent().height);
            vkCmdSetLineWidth(cb, std::clamp(m.size > 0.0f ? m.size : 3.0f, 1.0f, max_line_width()));
        }
        else
        {
            mp.params[1] = m.size > 0.0f ? m.size : 10.0f; // fixed pixel diameter
        }
        p.push_constants(cb, mp);
        const VkBuffer vb = m.vertices->handle();
        const VkDeviceSize offset = 0;
        vkCmdBindVertexBuffers(cb, 0, 1, &vb, &offset);
        vkCmdDraw(cb, m.count, 1, 0, 0);
    }
}

void ViewportRenderer::record_smooth_lines(VkCommandBuffer cb, const FrameContext& frame,
                                           std::span<const MarkItem> marks, const RenderSettings& settings,
                                           bool over) const
{
    const Pipeline& pipeline = over ? m_overlay_pipeline : m_line_pipeline;
    bool bound = false;
    for (const MarkItem& m : marks)
    {
        if (!m.smooth)
        {
            continue;
        }
        if (!std::exchange(bound, true))
        {
            pipeline.bind(cb);
        }
        DrawPushConstants pc{};
        const Eigen::Matrix4f mvp = frame.view_proj * m.model;
        std::copy_n(mvp.data(), 16, pc.mvp.begin());
        std::copy_n(settings.background.begin(), 3, pc.light_dir.begin());
        pc.color = m.color;
        pc.params[2] = m.size > 0.0f ? m.size : 1.5f;
        pc.depth[2] = 0.5f * static_cast<float>(m_target.extent().width);
        pc.depth[3] = 0.5f * static_cast<float>(m_target.extent().height);
        pipeline.push_constants(cb, pc);
        const VkBuffer vb = m.vertices->handle();
        const VkDeviceSize offset = 0;
        vkCmdBindVertexBuffers(cb, 0, 1, &vb, &offset);
        vkCmdDraw(cb, 6, m.count / 2, 0, 0);
    }
}

void ViewportRenderer::record(VkCommandBuffer cb, const Frustum& eye, std::span<const DrawItem> items,
                              std::span<const GlyphDrawItem> glyphs, std::span<const HighlightItem> highlight,
                              const RenderSettings& settings, std::span<const MarkItem> marks,
                              const RoomItems& room) const
{
    if (!m_target.valid())
    {
        return;
    }

    FrameContext frame;
    frame.proj = eye.projection_matrix();
    frame.view_proj = frame.proj * eye.view_matrix();
    frame.light_world = -eye.forward(); // headlight
    frame.shrink = 1.0f - settings.explode_value();
    frame.opacity = std::clamp(settings.surface_opacity, 0.0f, 1.0f);
    frame.transparent = frame.opacity < 1.0f;
    if (m_ctx.enabled_features().largePoints)
    {
        const auto& range = m_ctx.properties().limits.pointSizeRange;
        frame.node_max_size = std::clamp(settings.node_max_size, range[0], range[1]);
    }

    m_timer.begin(cb);
    // The outline mask is a separate render pass, so it goes before the viewport pass.
    m_selection.record_mask(cb, frame.view_proj, highlight, frame.shrink);
    if (!highlight.empty())
    {
        m_timer.mark(cb, "selection mask");
    }

    // Premultiplied alpha: a transparent background (images for papers) stays correct where
    // edges and outlines blend over it. Opaque backgrounds are unchanged.
    const auto& bg = settings.background;
    m_target.begin(cb, {bg[0] * bg[3], bg[1] * bg[3], bg[2] * bg[3], bg[3]});
    m_timer.mark(cb, "clear");

    const auto record_props = [&] {
        FrameContext plain = frame;
        plain.shrink = 1.0f;
        plain.opacity = 1.0f;
        plain.transparent = false;
        record_surfaces(cb, plain, room.props, RenderSettings{.tint_back_faces = false});
    };
    if (!room.props.empty())
    {
        record_props();
        m_timer.mark(cb, "props");
    }

    // Opaque surfaces first (they fill the depth buffer edges / nodes are tested against).
    // Transparent surfaces last, over the opaque edges / nodes: every surface layer in
    // front of an edge dims it, which keeps the depth order readable.
    if (settings.show_surface && !frame.transparent)
    {
        record_surfaces(cb, frame, items, settings);
        m_timer.mark(cb, "surfaces");
    }
    if (settings.show_edges)
    {
        record_edges(cb, frame, items, settings);
        m_timer.mark(cb, "edges");
    }
    if (settings.show_nodes)
    {
        record_nodes(cb, frame, items, settings);
        m_timer.mark(cb, "nodes");
    }
    if (!marks.empty())
    {
        record_marks(cb, frame, marks);
        m_timer.mark(cb, "marks");
    }
    if (!glyphs.empty())
    {
        m_glyphs.record(cb, frame.view_proj, frame.light_world, settings.lighting, m_color_maps.set(), glyphs);
        m_timer.mark(cb, "glyphs");
    }
    if (!marks.empty())
    {
        record_smooth_lines(cb, frame, marks, settings);
        m_timer.mark(cb, "smooth lines");
    }
    if (settings.show_surface && frame.transparent)
    {
        record_surfaces(cb, frame, items, settings);
        m_timer.mark(cb, "surfaces (transparent)");
    }

    if (!highlight.empty())
    {
        m_selection.record_overlay(cb, frame.view_proj, highlight, frame.shrink, settings.highlight);
        m_timer.mark(cb, "selection overlay");
    }

    m_room.record_tunnel(cb, eye, size(), room.tunnel);
    record_smooth_lines(cb, frame, room.overlays, settings, /*over=*/true);
    if (!room.pictures.empty())
    {
        m_room.record_pictures(cb, frame.view_proj, room.pictures);
        record_props(); // again: hands in front of a picture
    }
    record_smooth_lines(cb, frame, room.pointers, settings);
    m_timer.mark(cb, "room");

    m_target.end(cb);
    m_timer.mark(cb, "resolve");
}

} // namespace mesh_tools::viewer

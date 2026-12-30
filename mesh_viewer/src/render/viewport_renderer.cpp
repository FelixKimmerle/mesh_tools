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

void set_object_transform(DrawPushConstants& pc, const Frustum& eye, const Eigen::Vector3f& to_light,
                          const Eigen::Matrix4d& model)
{
    set_place(pc, eye.to_picture(model));
    const Eigen::Matrix3f rot_scale = model.topLeftCorner<3, 3>().cast<float>();
    const Eigen::Vector3f light_model = (rot_scale.inverse() * to_light).normalized();
    pc.light_dir = {light_model.x(), light_model.y(), light_model.z(), pc.light_dir[3]};
}

} // namespace

ViewportRenderer::ViewportRenderer(const VulkanContext& ctx, VkSampleCountFlagBits samples, bool sampled_as_light,
                                   bool for_history)
    : m_ctx(ctx),
      m_target(ctx, RenderTargetDesc{.samples = samples,
                                     .light_format = sampled_as_light ? VK_FORMAT_R8G8B8A8_SRGB : VK_FORMAT_UNDEFINED,
                                     .keep_depth = for_history}),
      m_for_history(for_history), m_color_maps(ctx), m_cell_layout(ctx),
      m_selection(ctx, m_target.render_pass(), m_target.samples()),
      m_glyphs(ctx, m_target.render_pass(), m_target.samples(), m_color_maps.set_layout()),
      m_room(ctx, m_target.render_pass(), m_target.samples(), m_color_maps.set_layout(),
             for_history ? PipelineBuilder::Alpha::Fade : PipelineBuilder::Alpha::Cover),
      m_order(ctx), m_timer(ctx)
{
    const VkRenderPass pass = m_target.render_pass();
    samples = m_target.samples();
    // Alpha, see the constructor's declaration.
    using Alpha = PipelineBuilder::Alpha;
    const Alpha of_scene = for_history ? Alpha::Keep : Alpha::Cover;
    const Alpha of_room = for_history ? Alpha::Fade : Alpha::Cover;

    // Faces: pushed back slightly in depth so edges / nodes on top don't z-fight.
    enum class Kind
    {
        Display,
        Surface,
        Cells,
    };
    auto surface_builder = [&](Kind kind) {
        PipelineBuilder b(ctx);
        b.topology(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST)
            .depth_bias(1.25f, 1.75f)
            .samples(samples)
            .push_constant_size(sizeof(DrawPushConstants))
            .descriptor_set_layout(m_color_maps.set_layout());
        if (kind == Kind::Cells)
        {
            b.shaders(shader_path("cell_surface.vert.spv"), shader_path("cell_surface.frag.spv"))
                .descriptor_set_layout(m_cell_layout.handle());
        }
        else if (kind == Kind::Display)
        {
            b.shaders(shader_path("display_surface.vert.spv"), shader_path("display_surface.frag.spv"))
                .vertex_input(display_surface_layout());
        }
        else
        {
            b.shaders(shader_path("surface.vert.spv"), shader_path("surface.frag.spv"))
                .vertex_input(surface_vertex_layout_with_scalars());
        }
        return b;
    };
    m_display_pipeline = surface_builder(Kind::Display).build(pass);
    m_surface_pipeline = surface_builder(Kind::Surface).build(pass);
    m_cell_surface_pipeline = surface_builder(Kind::Cells).build(pass);
    // Transparent: blended, depth tested but not written, so every layer shows (sorted by SurfaceOrder).
    auto transparent = [&](Kind kind) {
        return surface_builder(kind).alpha_blending(true).depth(true, false, VK_COMPARE_OP_LESS_OR_EQUAL).build(pass);
    };
    m_display_blend_pipeline = transparent(Kind::Display);
    m_surface_blend_pipeline = transparent(Kind::Surface);
    m_cell_surface_blend_pipeline = transparent(Kind::Cells);

    auto edge_builder = [&] {
        PipelineBuilder b(ctx);
        b.topology(VK_PRIMITIVE_TOPOLOGY_LINE_LIST)
            .alpha_blending(true) // fading out when short
            .blended_alpha(of_scene)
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
            .blended_alpha(of_scene)
            .depth(true, true, VK_COMPARE_OP_LESS_OR_EQUAL)
            .samples(samples)
            .push_constant_size(sizeof(DrawPushConstants));
        return b;
    };
    m_node_pipeline = node_builder()
                          .shaders(shader_path("node.vert.spv"), shader_path("node.frag.spv"))
                          .vertex_input(wire_vertex_layout())
                          .build(pass);
    // The soft edges hide nothing: no depth written, drawn after everything opaque. (Faint lines as well move on their
    // own: mixed with the pictures before while the scene moves, they would break into dashes.)
    const Alpha of_lines = for_history ? Alpha::Clear : Alpha::Cover;
    const auto line_pipeline = [&](VkCompareOp compare) {
        return PipelineBuilder(ctx)
            .topology(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST)
            .alpha_blending(true)
            .blended_alpha(of_lines)
            .depth(true, false, compare)
            .samples(samples)
            .push_constant_size(sizeof(DrawPushConstants))
            .shaders(shader_path("line.vert.spv"), shader_path("line.frag.spv"))
            .vertex_input(line_vertex_layout())
            .build(pass);
    };
    m_line_pipeline = line_pipeline(VK_COMPARE_OP_LESS_OR_EQUAL);
    m_overlay_pipeline = line_pipeline(VK_COMPARE_OP_ALWAYS);
    m_cover_pipeline = PipelineBuilder(ctx)
                           .depth(true, true, VK_COMPARE_OP_ALWAYS)
                           .depth_only()
                           .samples(samples)
                           .shaders(shader_path("fullscreen.vert.spv"), shader_path("mask.frag.spv"))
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

ViewportRenderer::LineLook ViewportRenderer::line_look(float width) const
{
    const float wanted = std::max(width, 1.0f) * m_pixel_scale;
    const float drawn = std::clamp(wanted, 1.0f, max_line_width());
    return {.width = drawn, .opacity = std::min(wanted / drawn, 1.0f)};
}

void ViewportRenderer::resize(uint32_t width, uint32_t height)
{
    if (m_target.resize(width, height))
    {
        m_selection.resize(width, height);
    }
    m_part = m_target.extent();
}

void ViewportRenderer::draw_part(uint32_t width, uint32_t height)
{
    const VkExtent2D all = m_target.extent();
    m_part = {std::clamp(width, 1u, std::max(all.width, 1u)), std::clamp(height, 1u, std::max(all.height, 1u))};
}

std::optional<ChunkCuller> ViewportRenderer::culler(const FrameContext& frame, const DrawItem& item, bool surface_shown,
                                                    float border, bool near_first) const
{
    if (!m_skip_hidden)
    {
        return std::nullopt;
    }
    ChunkCuller c(frame.eye, item.model, border);
    if (frame.covered)
    {
        Frustum part = *frame.covered;
        part.half -= border * frame.eye.half;
        c.skip_covered(part, item.model);
    }
    const auto& blocks = item.visible_blocks;
    if (item.mesh && surface_shown && !frame.transparent && frame.shrink == 1.0f && item.mesh->closed() &&
        std::find(blocks.begin(), blocks.end(), uint8_t(0)) == blocks.end())
    {
        c.skip_back(item.mesh->lo(), item.mesh->hi());
    }
    c.set_near_first(near_first);
    return c;
}

void ViewportRenderer::record_surfaces(VkCommandBuffer cb, const FrameContext& frame, std::span<const DrawItem> items,
                                       const RenderSettings& settings) const
{
    const Pipeline& display = frame.transparent ? m_display_blend_pipeline : m_display_pipeline;
    const Pipeline& surface = frame.transparent ? m_surface_blend_pipeline : m_surface_pipeline;
    const Pipeline& cell_surface = frame.transparent ? m_cell_surface_blend_pipeline : m_cell_surface_pipeline;
    const VkDescriptorSet color_maps_set = m_color_maps.set();

    DrawPushConstants pc{};
    pc.params[0] = frame.shrink;
    // Bit flags: 1 = lighting, 2 = back-face tint, 4 = one value per face, 8 = light in the room
    // (surface_shading.glsl).
    const float look = (settings.lighting ? 1.0f : 0.0f) + (settings.tint_back_faces ? 2.0f : 0.0f) +
                       (frame.light.in_room ? 8.0f : 0.0f);
    // Pixel size at eye depth 1 (surface_shading.glsl: back faces pushed back).
    pc.depth[1] = 2.0f / (std::abs(frame.proj(1, 1)) * size().y());

    const bool opaque = !frame.transparent;
    const Pipeline* bound = nullptr;
    const auto prepare = [&](const DrawItem& item) -> const Pipeline& {
        const Pipeline& p = item.cells ? cell_surface : frame.shrink == 1.0f ? display : surface;
        if (bound != &p)
        {
            p.bind(cb);
            bound = &p;
            vkCmdBindDescriptorSets(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout(), 0, 1, &color_maps_set, 0, nullptr);
        }
        const bool own_way = m_for_history && (item.moves || frame.room);
        pc.light_dir[3] = own_way && opaque ? 0.0f : frame.opacity;
        set_object_transform(pc, own_way ? frame.steady : frame.eye, frame.light.towards, item.model);
        pc.color = item.color.value_or(settings.surface_color);
        pc.params[2] = look + (item.one_value_per_face ? 4.0f : 0.0f);
        pc.params[3] = float(item.color_map);
        const float span = item.range_max - item.range_min;
        pc.depth[2] = item.range_min;
        pc.depth[3] = span > 0.0f ? 1.0f / span : 0.0f;
        p.push_constants(cb, pc);
        return p;
    };

    if (frame.order && !frame.order->draws().empty())
    {
        const DrawItem* last = nullptr;
        vkCmdBindIndexBuffer(cb, frame.order->indices(), 0, VK_INDEX_TYPE_UINT32);
        for (const SurfaceDraw& draw : frame.order->draws())
        {
            const DrawItem& item = items[draw.object];
            if (!item.cells && !item.mesh)
            {
                continue;
            }
            if (std::exchange(last, &item) != &item)
            {
                const Pipeline& p = prepare(item);
                if (item.cells)
                {
                    item.cells->bind(cb, p.layout(), 1, item.cell_descriptor);
                }
                else if (&p == &display)
                {
                    item.mesh->bind_display_surface(cb, item.display_scalars);
                }
                else
                {
                    item.mesh->bind_surface(cb, item.surface_scalars);
                }
            }
            vkCmdDrawIndexed(cb, draw.count, 1, draw.first, 0, draw.block); // instance index = block
        }
        return;
    }
    for (const auto& item : items)
    {
        const Pipeline& p = prepare(item);
        if (item.cells)
        {
            item.cells->draw_surface(cb, p.layout(), 1, item.visible_blocks,
                                     culler(frame, item, /*surface_shown=*/true, 0.0f, /*near_first=*/opaque),
                                     item.cell_descriptor);
        }
        else if (item.mesh && &p == &display)
        {
            item.mesh->draw_display_surface(cb, item.visible_blocks, item.display_scalars,
                                            culler(frame, item, /*surface_shown=*/true, 0.0f, /*near_first=*/opaque));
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
    // Fading out looks at the sizes in the settings' pixels: the same edges at any set_pixel_scale().
    const Eigen::Vector2f settings_size = size() / m_pixel_scale;
    pc.depth[2] = 0.5f * settings_size.x();
    pc.depth[3] = 0.5f * settings_size.y();

    const LineLook line = line_look(settings.edge_width);
    pc.color[3] *= line.opacity;
    // dense edges: opacity as for a thinner line (edge_fade.glsl)
    pc.params[2] = std::clamp(settings.edge_width, 1.0f, max_line_width());
    const Pipeline* bound = nullptr;
    for (const auto& item : items)
    {
        const Pipeline& p = item.cells ? m_cell_edge_pipeline : m_edge_pipeline;
        if (bound != &p)
        {
            p.bind(cb);
            bound = &p;
            vkCmdSetLineWidth(cb, line.width);
        }
        set_object_transform(pc, item.moves ? frame.steady : frame.eye, frame.light.towards, item.model);
        pc.light_dir = {};
        if (frame.between_eyes)
        {
            const Eigen::Vector4f at =
                (item.model.inverse() * frame.between_eyes->cast<double>().homogeneous()).cast<float>();
            const Eigen::Vector2f px = 0.5f * settings_size.cwiseQuotient(frame.eye.half);
            pc.light_dir = {at.x(), at.y(), at.z(), px.x() * px.y()};
        }
        p.push_constants(cb, pc);
        std::optional<ChunkCuller> visible = culler(frame, item, settings.show_surface);
        if (visible)
        {
            visible->skip_faded_edges(pc.params[1], settings_size, frame.between_eyes);
        }
        if (item.cells)
        {
            item.cells->draw_edges(cb, p.layout(), 0, item.visible_blocks, visible);
        }
        else if (item.mesh)
        {
            item.mesh->draw_edges(cb, item.visible_blocks, visible);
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
    pc.depth[1] = node_pull_to_camera; // nodes win against the edges ending in them
    pc.depth[3] = settings.node_min_size * m_pixel_scale;

    // Pixel diameter = world diameter * proj(1,1) * height / 2 / eye depth (= clip w).
    const float px_per_world_at_depth_1 = std::abs(frame.proj(1, 1)) * 0.5f * size().y();
    // Exploded view: every cell draws its own copy of its nodes (~20x as many on tet meshes)
    // and the edges shrink, so the nodes shrink twice: ~half size at the default gap.
    const float explode_factor = frame.shrink * frame.shrink;

    const Pipeline* bound = nullptr;
    for (const auto& item : items)
    {
        set_object_transform(pc, item.moves ? frame.steady : frame.eye, frame.light.towards, item.model);
        const float model_scale = static_cast<float>(item.model.topLeftCorner<3, 3>().col(0).norm());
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
        // (half a node may reach into the picture; 2 / size: from pixels to a fraction)
        const float border = frame.node_max_size / std::max(size().minCoeff(), 1.0f);
        const std::optional<ChunkCuller> visible = culler(frame, item, settings.show_surface, border);
        if (item.cells)
        {
            item.cells->draw_nodes(cb, p.layout(), 0, item.visible_blocks, visible);
        }
        else if (item.mesh)
        {
            item.mesh->draw_nodes(cb, item.visible_blocks, visible);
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
        set_place(mp, frame.eye.to_picture(m.model));
        mp.color = m.color;
        mp.params[0] = 1.0f; // no shrink (centers are the positions anyway)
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
            mp.depth[2] = 0.5f * size().x();
            mp.depth[3] = 0.5f * size().y();
            const LineLook line = line_look(m.size > 0.0f ? m.size : 3.0f);
            mp.color[3] *= line.opacity;
            vkCmdSetLineWidth(cb, line.width);
        }
        else
        {
            mp.params[1] = (m.size > 0.0f ? m.size : 10.0f) * m_pixel_scale; // fixed pixel diameter
        }
        p.push_constants(cb, mp);
        const VkBuffer vb = m.vertices->handle();
        const VkDeviceSize offset = 0;
        vkCmdBindVertexBuffers(cb, 0, 1, &vb, &offset);
        vkCmdDraw(cb, m.count, 1, 0, 0);
    }
}

// Nothing is nearer than what this draws: the rest costs no pixels there.
void ViewportRenderer::cover(VkCommandBuffer cb, std::span<const VkRect2D> parts) const
{
    m_cover_pipeline.bind(cb);
    for (const VkRect2D& part : parts)
    {
        vkCmdSetScissor(cb, 0, 1, &part);
        vkCmdDraw(cb, 3, 1, 0, 0);
    }
    const VkRect2D all{{0, 0}, m_part};
    vkCmdSetScissor(cb, 0, 1, &all);
}

void ViewportRenderer::cover_corners(VkCommandBuffer cb) const
{
    constexpr int steps = 12;      // from the top to the middle
    constexpr float margin = 4.0f; // px: filters read the neighbors of what is seen
    const Eigen::Vector2f half = 0.5f * size();
    std::vector<VkRect2D> parts;
    for (int i = 0; i < steps; ++i)
    {
        // A row beside the ellipse, as far as it goes where the ellipse is widest: at the row's inner end.
        const auto y_of = [&](int k) { return int32_t(half.y() * (1.0f - std::cos(1.5707963f * float(k) / steps))); };
        const int32_t top = y_of(i), bottom = y_of(i + 1);
        const float y = std::max(0.0f, half.y() - float(bottom)) / (half.y() + margin);
        const auto width = int32_t(half.x() - (half.x() + margin) * std::sqrt(std::max(0.0f, 1.0f - y * y)));
        if (width <= 0 || bottom <= top)
        {
            continue;
        }
        const VkExtent2D extent{uint32_t(width), uint32_t(bottom - top)};
        const int32_t right = int32_t(m_part.width) - width, below = int32_t(m_part.height) - bottom;
        for (const VkOffset2D at : {VkOffset2D{0, top}, {right, top}, {0, below}, {right, below}})
        {
            parts.push_back({at, extent});
        }
    }
    cover(cb, parts);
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
        set_place(pc, frame.steady.to_picture(m.model));
        std::copy_n(settings.background.begin(), 3, pc.light_dir.begin());
        pc.color = m.color;
        pc.params = {m.fade.around.x(), m.fade.around.y(), (m.size > 0.0f ? m.size : 1.5f) * m_pixel_scale,
                     m.fade.around.z()};
        pc.light_dir[3] = m.fade.begin;
        pc.depth[1] = m.fade.end;
        pc.depth[2] = 0.5f * size().x();
        pc.depth[3] = 0.5f * size().y();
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
    frame.eye = frame.steady = eye;
    frame.eye.center += 2.0f * Eigen::Vector2f(m_shift.x(), -m_shift.y()).cwiseProduct(eye.half).cwiseQuotient(size());
    frame.proj = eye.projection_matrix();
    frame.light = {.towards = room.light.value_or(-eye.forward()), .in_room = room.light.has_value()};
    frame.between_eyes = room.between_eyes;
    frame.covered = m_covered;
    frame.shrink = 1.0f - settings.explode_value();
    frame.opacity = std::clamp(settings.surface_opacity, 0.0f, 1.0f);
    frame.transparent = frame.opacity < 1.0f;
    if (m_ctx.enabled_features().largePoints)
    {
        const auto& range = m_ctx.properties().limits.pointSizeRange;
        frame.node_max_size = std::clamp(settings.node_max_size * m_pixel_scale, range[0], range[1]);
    }

    m_timer.begin(cb);
    // The outline mask is a separate render pass, so it goes before the viewport pass.
    m_selection.record_mask(cb, frame.eye, highlight, frame.shrink, m_part);
    if (!highlight.empty())
    {
        m_timer.mark(cb, "selection mask");
    }

    // Premultiplied alpha: a transparent background (images for papers) stays correct where
    // edges and outlines blend over it. Opaque backgrounds are unchanged.
    const auto& bg = settings.background;
    m_target.begin(cb, {bg[0] * bg[3], bg[1] * bg[3], bg[2] * bg[3], m_for_history ? 1.0f : bg[3]}, m_part);
    if (m_covered)
    {
        const Eigen::Vector2f lo = (m_covered->center - m_covered->half - eye.center).cwiseQuotient(eye.half);
        const Eigen::Vector2f hi = (m_covered->center + m_covered->half - eye.center).cwiseQuotient(eye.half);
        const auto pixel = [](float ndc, float n) { return std::clamp(0.5f * (ndc + 1.0f) * n, 0.0f, n); };
        const int32_t left = int32_t(std::ceil(pixel(lo.x(), size().x())));
        const int32_t right = int32_t(std::floor(pixel(hi.x(), size().x())));
        const int32_t top = int32_t(std::ceil(pixel(-hi.y(), size().y())));
        const int32_t bottom = int32_t(std::floor(pixel(-lo.y(), size().y())));
        if (left < right && top < bottom)
        {
            const VkRect2D part{{left, top}, {uint32_t(right - left), uint32_t(bottom - top)}};
            cover(cb, {&part, 1});
        }
    }
    if (m_round)
    {
        cover_corners(cb);
    }
    m_timer.mark(cb, "clear");

    const auto record_props = [&] {
        FrameContext plain = frame;
        plain.shrink = 1.0f;
        plain.opacity = 1.0f;
        plain.transparent = false;
        plain.order = nullptr;
        plain.room = true;
        plain.covered.reset(); // (drawn again over the pictures)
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
        m_glyphs.record(cb, frame.eye, frame.light, settings.lighting, m_color_maps.set(), glyphs);
        m_timer.mark(cb, "glyphs");
    }
    if (!marks.empty())
    {
        record_smooth_lines(cb, frame, marks, settings);
        m_timer.mark(cb, "smooth lines");
    }
    if (settings.show_surface && frame.transparent)
    {
        frame.order = room.order;
        if (!frame.order)
        {
            m_order.update(items, frame.shrink, eye.eye.cast<float>(), m_max_sorting_ms);
            frame.order = &m_order;
        }
        record_surfaces(cb, frame, items, settings);
        m_timer.mark(cb, "surfaces (transparent)");
    }

    if (!highlight.empty())
    {
        HighlightStyle style = settings.highlight;
        style.outline_width *= m_pixel_scale;
        m_selection.record_overlay(cb, frame.eye, highlight, frame.shrink, style);
        m_timer.mark(cb, "selection overlay");
    }

    m_room.record_tunnel(cb, eye, size(), room.tunnel);
    record_smooth_lines(cb, frame, room.overlays, settings, /*over=*/true);
    if (!room.pictures.empty())
    {
        m_room.record_pictures(cb, eye, room.pictures);
        record_props(); // again: hands in front of a picture
    }
    record_smooth_lines(cb, frame, room.pointers, settings);
    m_timer.mark(cb, "room");

    m_target.end(cb);
    m_timer.mark(cb, "resolve");
}

} // namespace mesh_tools::viewer

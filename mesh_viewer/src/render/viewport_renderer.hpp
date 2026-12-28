#pragma once

#include "camera.hpp"
#include "color_map_texture.hpp"
#include "face_geometry.hpp"
#include "glyph_renderer.hpp"
#include "gpu_cells.hpp"
#include "render_settings.hpp"
#include "room_renderer.hpp"
#include "scene/selection.hpp"
#include "selection_renderer.hpp"
#include "vulkan/gpu_timer.hpp"
#include "vulkan/pipeline.hpp"
#include "vulkan/render_target.hpp"

#include <Eigen/Dense>
#include <imgui.h>
#include <volk.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace mesh_tools::viewer
{

class VulkanContext;
class GpuMesh;

// One mesh instance to draw: explicit geometry (GpuMesh) or the exploded per-cell
// geometry drawn by vertex pulling (GpuCells), plus its CPU side.
struct DrawItem
{
    const GpuMesh* mesh = nullptr;
    const GpuCells* cells = nullptr;
    std::shared_ptr<const FaceGeometry> faces; // CPU side of `mesh` / `cells` (picking, labels, node size)
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
    std::span<const uint8_t> visible_blocks; // empty: all blocks visible
    ObjectId object = 0;

    // Surface coloring: a color map row for the scalars, or one of the two special values below.
    static constexpr int block_colors = -1; // per-block colors stored in the vertices
    static constexpr int solid_color = -2;  // `color`, else RenderSettings::surface_color
    int color_map = solid_color;
    float range_min = 0.0f;
    float range_max = 1.0f;
    std::optional<std::array<float, 4>> color; // solid_color: its own
    // Optional per-view GPU scalar overrides (null: use GpuMesh's / GpuCells' default scalars).
    const Buffer* surface_scalars = nullptr;
    VkDescriptorSet cell_descriptor = VK_NULL_HANDLE;
};

// Marked nodes or edges (MarkSet): wire vertices drawn in one color, on top of the mesh's own.
struct MarkItem
{
    const Buffer* vertices = nullptr; // WireVertex
    uint32_t count = 0;               // vertices (edges: 2 per edge)
    bool edges = false;               // line list, else points
    std::array<float, 4> color = {1.0f, 0.2f, 0.2f, 1.0f};
    float size = 0.0f; // nodes: diameter, edges: width (px); 0: a default
    // Edges: soft lines whose brightness does not depend on where they lie between the pixels, so they do not
    // shimmer while they move (thin lines on the background: grids). The opacity is that of the light.
    bool smooth = false;
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
    ObjectId object = 0; // the mesh they belong to, if any
};

// What is around the scene when somebody is in it with a headset, and not part of it.
struct RoomItems
{
    std::vector<DrawItem> props;       // opaque lit surfaces without edges, whatever the settings (controllers)
    Tunnel tunnel;                     // hides the scene, not what follows
    std::vector<MarkItem> overlays;    // smooth lines, over the scene
    std::vector<PictureItem> pictures; // over the scene, in this order (far ones first)
    std::vector<MarkItem> pointers;    // smooth lines, over the pictures
};

// Renders the 3D scene into an offscreen RenderTarget that the UI shows as an image.
//
// Draw order: props, opaque surfaces, edges, nodes, glyphs, smooth lines, transparent surfaces,
// selection highlight, the other things of the room (RoomItems).
//
// To add a new kind of geometry (e.g. clipping planes, a grid): write a small
// renderer class like GlyphRenderer (vertex layout, shaders in shaders/, a
// Pipeline built with PipelineBuilder, a record() method), own it here and call
// its record() from record() at the right place in the draw order.
class ViewportRenderer
{
  public:
    // `samples`: multisample anti-aliasing (the largest the device supports up to it).
    explicit ViewportRenderer(const VulkanContext& ctx, VkSampleCountFlagBits samples = VK_SAMPLE_COUNT_4_BIT);

    ViewportRenderer(const ViewportRenderer&) = delete;
    ViewportRenderer& operator=(const ViewportRenderer&) = delete;

    // Resizes the offscreen target to the viewport panel size (in pixels).
    void resize(uint32_t width, uint32_t height);

    // Records the viewport render pass, as seen from `eye` (Camera::frustum() for aspect(), or a
    // headset's eye). Call before the swapchain / ImGui pass.
    // `highlight`: selected triangles (see Scene::highlight_items), may be empty.
    void record(VkCommandBuffer cb, const Frustum& eye, std::span<const DrawItem> items,
                std::span<const GlyphDrawItem> glyphs, std::span<const HighlightItem> highlight,
                const RenderSettings& settings, std::span<const MarkItem> marks = {},
                const RoomItems& room = {}) const;

    ImTextureID texture_id() const
    {
        return m_target.texture_id();
    }
    bool ready() const
    {
        return m_target.valid();
    }
    // The rendered image (premultiplied alpha; SHADER_READ_ONLY_OPTIMAL), for copies (ImageFrame).
    VkImage image() const
    {
        return m_target.displayed_image();
    }
    float aspect() const
    {
        return m_target.aspect();
    }
    // Size of the offscreen target in pixels (picking works in these coordinates).
    Eigen::Vector2f size() const
    {
        const VkExtent2D e = m_target.extent();
        return {static_cast<float>(e.width), static_cast<float>(e.height)};
    }
    // Samples per pixel actually used (see the constructor).
    VkSampleCountFlagBits samples() const
    {
        return m_target.samples();
    }
    // Largest supported line width (1 if the device lacks the wideLines feature).
    float max_line_width() const;
    // GPU time of the passes of record() (a few frames behind).
    const GpuTimer& gpu_timer() const
    {
        return m_timer;
    }

  private:
    struct FrameContext
    {
        Eigen::Matrix4f proj;
        Eigen::Matrix4f view_proj;
        Eigen::Vector3f light_world;
        float shrink = 1.0f;
        float node_max_size = 1.0f;
        float opacity = 1.0f;
        bool transparent = false;
    };

    void record_surfaces(VkCommandBuffer cb, const FrameContext& frame, std::span<const DrawItem> items,
                         const RenderSettings& settings) const;
    void record_edges(VkCommandBuffer cb, const FrameContext& frame, std::span<const DrawItem> items,
                      const RenderSettings& settings) const;
    void record_nodes(VkCommandBuffer cb, const FrameContext& frame, std::span<const DrawItem> items,
                      const RenderSettings& settings) const;
    void record_marks(VkCommandBuffer cb, const FrameContext& frame, std::span<const MarkItem> marks) const;
    // `over`: nothing hides them.
    void record_smooth_lines(VkCommandBuffer cb, const FrameContext& frame, std::span<const MarkItem> marks,
                             const RenderSettings& settings, bool over = false) const;

    const VulkanContext& m_ctx;
    RenderTarget m_target;
    ColorMapTexture m_color_maps;
    Pipeline m_surface_pipeline;
    Pipeline m_surface_blend_pipeline; // transparent surfaces (opacity < 1)
    Pipeline m_edge_pipeline;
    Pipeline m_node_pipeline;
    Pipeline m_line_pipeline; // MarkItem::smooth
    Pipeline m_overlay_pipeline;
    // Per-cell geometry (vertex pulling, GpuCells): same passes, no vertex input.
    CellSetLayout m_cell_layout;
    Pipeline m_cell_surface_pipeline; // set 0: color maps, set 1: cells
    Pipeline m_cell_surface_blend_pipeline;
    Pipeline m_cell_edge_pipeline; // set 0: cells
    Pipeline m_cell_node_pipeline;
    GlyphRenderer m_glyphs;
    SelectionRenderer m_selection;
    RoomRenderer m_room;
    mutable GpuTimer m_timer; // record() is const; the timer is bookkeeping only
};

} // namespace mesh_tools::viewer

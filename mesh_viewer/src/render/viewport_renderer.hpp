#pragma once

#include "camera.hpp"
#include "color_map_texture.hpp"
#include "draw_chunks.hpp"
#include "face_geometry.hpp"
#include "glyph_renderer.hpp"
#include "gpu_cells.hpp"
#include "render_settings.hpp"
#include "room_renderer.hpp"
#include "scene/selection.hpp"
#include "selection_renderer.hpp"
#include "surface_order.hpp"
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
    Eigen::Matrix4d model = Eigen::Matrix4d::Identity();
    std::span<const uint8_t> visible_blocks; // empty: all blocks visible
    ObjectId object = 0;
    bool moves = false; // against the rest of the scene, right now (ViewportRenderer::set_shift())

    // Surface coloring: a color map row for the scalars, or one of the two special values below.
    static constexpr int block_colors = -1; // per-block colors stored in the vertices
    static constexpr int solid_color = -2;  // `color`, else RenderSettings::surface_color
    int color_map = solid_color;
    float range_min = 0.0f;
    float range_max = 1.0f;
    std::optional<std::array<float, 4>> color; // solid_color: its own
    // The values behind `color_map`.
    const Buffer* display_scalars = nullptr;          // GpuMesh::draw_display_surface()
    const Buffer* surface_scalars = nullptr;          // GpuMesh::draw_surface() (with a gap)
    bool one_value_per_face = false;                  // cell data (else interpolated between the corners)
    VkDescriptorSet cell_descriptor = VK_NULL_HANDLE; // null: GpuCells' default scalars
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
    // Smooth edges end softly around a point (of the model): they are gone at the distance `end`. 0: they do not.
    struct Fade
    {
        Eigen::Vector3f around = Eigen::Vector3f::Zero();
        float begin = 0.0f, end = 0.0f;
    } fade;
    Eigen::Matrix4d model = Eigen::Matrix4d::Identity();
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
    // Direction to the light, in the scene. None: it is at the viewer's eyes and turns with them.
    std::optional<Eigen::Vector3f> light;
    // The point between the eyes, in the scene: what depends on how large something looks is decided from there, the
    // same for both of them. None: from the view's own eye.
    std::optional<Eigen::Vector3f> between_eyes;
    // Order of the transparent surfaces, the same for both eyes. Null: the renderer sorts them for its eye.
    const SurfaceOrder* order = nullptr;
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
    // `sampled_as_light`: light_view() is needed.
    // `for_history`: the picture is one of those for a PictureHistory. Then depth_view() can be read, and alpha says
    // what the picture shows: 1: the scene, 0: what moves on its own (RoomItems, soft lines, DrawItem::moves).
    explicit ViewportRenderer(const VulkanContext& ctx, VkSampleCountFlagBits samples = VK_SAMPLE_COUNT_4_BIT,
                              bool sampled_as_light = false, bool for_history = false);

    ViewportRenderer(const ViewportRenderer&) = delete;
    ViewportRenderer& operator=(const ViewportRenderer&) = delete;

    // Resizes the offscreen target to the viewport panel size (in pixels).
    void resize(uint32_t width, uint32_t height);
    // From now on only the top left part of the target is drawn, as if it were the whole picture (until resize()).
    // Other than resize(), this costs nothing.
    void draw_part(uint32_t width, uint32_t height);

    // Sizes in pixels (width of lines, ...) are meant for a picture with 1 / `scale` as many pixels in each direction
    // as this one, which will be shown just as large. 0.5: a line of 1 px is half a pixel wide (drawn as a whole one
    // with half the opacity).
    void set_pixel_scale(float scale)
    {
        m_pixel_scale = scale;
    }
    // Every pixel sees what is this far to the right and down of it, in pixels (PictureHistory). Not of what moves on
    // its own.
    void set_shift(const Eigen::Vector2f& pixels)
    {
        m_shift = pixels;
    }
    // Something else will cover this part of the picture (same eye): what is only there need not be drawn.
    void set_covered(const std::optional<Frustum>& part)
    {
        m_covered = part;
    }
    // Only the ellipse that fits into the picture will be seen: the corners need not be drawn.
    void set_round(bool on)
    {
        m_round = on;
    }

    // Records the viewport render pass, as seen from `eye` (Camera::frustum() for aspect(), or a
    // headset's eye). Call before the swapchain / ImGui pass.
    // `highlight`: selected triangles (see Scene::highlight_items), may be empty.
    void record(VkCommandBuffer cb, const Frustum& eye, std::span<const DrawItem> items,
                std::span<const GlyphDrawItem> glyphs, std::span<const HighlightItem> highlight,
                const RenderSettings& settings, std::span<const MarkItem> marks = {}, const RoomItems& room = {}) const;

    // Chunks of a mesh that do not show in the picture are not drawn (draw_chunks.hpp). It must not make a
    // difference: off to check that.
    void set_skip_hidden(bool on)
    {
        m_skip_hidden = on;
    }

    // Transparent surfaces are sorted for every picture (surface_order.hpp). A window rather shows the order of
    // the picture before than wait longer than this; images for files wait as long as it takes.
    static constexpr double window_sorting_ms = 8.0;
    void set_max_sorting_ms(double ms)
    {
        m_max_sorting_ms = ms;
    }
    // The last picture shows an older order: draw it again.
    bool sorting() const
    {
        return !m_order.up_to_date();
    }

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
    VkImageView view() const // values of a display
    {
        return m_target.displayed_view();
    }
    VkImageView light_view() const // linear colors
    {
        return m_target.light_view();
    }
    VkImageView depth_view() const
    {
        return m_target.depth_view();
    }
    float aspect() const
    {
        return m_target.aspect();
    }
    // Size of the picture in pixels (picking works in these coordinates).
    Eigen::Vector2f size() const
    {
        return {static_cast<float>(m_part.width), static_cast<float>(m_part.height)};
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
        Frustum eye;    // for the scene, with set_shift()
        Frustum steady; // for the rest
        Eigen::Matrix4f proj;
        Light light;
        std::optional<Eigen::Vector3f> between_eyes;
        std::optional<Frustum> covered; // set_covered(), not for things that are drawn over the scene
        float shrink = 1.0f;
        float node_max_size = 1.0f;
        float opacity = 1.0f;
        bool transparent = false;
        bool room = false;                   // RoomItems, not the scene
        const SurfaceOrder* order = nullptr; // of the transparent surfaces
    };

    // What shows of an item. `surface_shown`: its front hides its back. `near_first`: see ChunkCuller.
    std::optional<ChunkCuller> culler(const FrameContext& frame, const DrawItem& item, bool surface_shown,
                                      float border = 0.0f, bool near_first = false) const;

    void record_surfaces(VkCommandBuffer cb, const FrameContext& frame, std::span<const DrawItem> items,
                         const RenderSettings& settings) const;
    void record_edges(VkCommandBuffer cb, const FrameContext& frame, std::span<const DrawItem> items,
                      const RenderSettings& settings) const;
    void record_nodes(VkCommandBuffer cb, const FrameContext& frame, std::span<const DrawItem> items,
                      const RenderSettings& settings) const;
    void record_marks(VkCommandBuffer cb, const FrameContext& frame, std::span<const MarkItem> marks) const;
    // `over`: nothing hides them.
    void cover(VkCommandBuffer cb, std::span<const VkRect2D> parts) const;
    void cover_corners(VkCommandBuffer cb) const;
    void record_smooth_lines(VkCommandBuffer cb, const FrameContext& frame, std::span<const MarkItem> marks,
                             const RenderSettings& settings, bool over = false) const;

    // What to draw for a line that should be `width` pixels wide (set_pixel_scale()): at least one pixel, with less
    // opacity if that is too much.
    struct LineLook
    {
        float width = 1.0f;
        float opacity = 1.0f;
    };
    LineLook line_look(float width) const;

    const VulkanContext& m_ctx;
    RenderTarget m_target;
    VkExtent2D m_part{}; // of it that is drawn
    bool m_for_history = false;
    Eigen::Vector2f m_shift = Eigen::Vector2f::Zero();
    float m_pixel_scale = 1.0f;
    std::optional<Frustum> m_covered;
    bool m_round = false;
    ColorMapTexture m_color_maps;
    // GpuMesh: without and with a gap between the cells, and transparent (opacity < 1).
    Pipeline m_display_pipeline;
    Pipeline m_display_blend_pipeline;
    Pipeline m_surface_pipeline;
    Pipeline m_surface_blend_pipeline;
    Pipeline m_edge_pipeline;
    Pipeline m_node_pipeline;
    Pipeline m_line_pipeline; // MarkItem::smooth
    Pipeline m_overlay_pipeline;
    Pipeline m_cover_pipeline; // set_covered()
    // Per-cell geometry (vertex pulling, GpuCells): same passes, no vertex input.
    CellSetLayout m_cell_layout;
    Pipeline m_cell_surface_pipeline; // set 0: color maps, set 1: cells
    Pipeline m_cell_surface_blend_pipeline;
    Pipeline m_cell_edge_pipeline; // set 0: cells
    Pipeline m_cell_node_pipeline;
    GlyphRenderer m_glyphs;
    SelectionRenderer m_selection;
    RoomRenderer m_room;
    bool m_skip_hidden = true;
    double m_max_sorting_ms = SurfaceOrder::wait;
    mutable SurfaceOrder m_order;
    mutable GpuTimer m_timer; // record() is const; the timer is bookkeeping only
};

} // namespace mesh_tools::viewer

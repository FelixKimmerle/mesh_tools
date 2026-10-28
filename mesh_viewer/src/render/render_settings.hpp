#pragma once

#include <array>

namespace mesh_tools::viewer
{

// Exploded view: every cell shrinks towards its center so the inside becomes visible.
// toggle() animates between 0 and the configured gap.
struct ExplodeControl
{
    bool enabled = false;
    float gap = 0.3f;       // configured gap (fraction a cell shrinks by), 0..0.9
    float value = 0.0f;     // current (animated) gap used for rendering
    float duration = 0.35f; // seconds for a full 0 -> gap transition

    void toggle()
    {
        enabled = !enabled;
    }
    // Moves `value` towards its target. Returns true while animating.
    bool update(float dt)
    {
        const float target = enabled ? gap : 0.0f;
        if (value == target)
            return false;
        const float step = (gap > 0.0f ? gap : 1.0f) * dt / duration;
        value = value < target ? (value + step > target ? target : value + step)
                               : (value - step < target ? target : value - step);
        return true;
    }
    bool active() const
    {
        return enabled || value > 0.0f;
    }
};

// How a click finds the clicked cell (both give the same result; see picking/).
enum class PickMethod
{
    RayTracing,  // CPU: ray through the pixel against a BVH of the triangles
    GpuIdBuffer, // GPU: render object / face ids, read back the clicked pixel
};

// Look of the selection highlight (see SelectionRenderer).
struct HighlightStyle
{
    std::array<float, 4> color = {1.0f, 0.55f, 0.0f, 1.0f}; // outline; the fill uses it with `fill_alpha`
    float fill_alpha = 0.35f;
    float outline_width = 2.0f; // px
};

// User-facing display options of the 3D viewport.
struct RenderSettings
{
    PickMethod pick_method = PickMethod::RayTracing;
    bool pick_compare = false; // also run the other method and log whether both agree
    HighlightStyle highlight;

    bool show_surface = true;
    bool show_edges = true;
    bool show_nodes = false;
    bool lighting = true;

    ExplodeControl explode;

    // Nodes are sized in world space (a fraction of the mean edge length), so they
    // scale with zooming like the elements; clamped to node_max_size and faded out below
    // node_min_size so dense meshes don't drown in nodes when zoomed out.
    float node_scale = 0.25f;   // node diameter / mean edge length
    float node_max_size = 8.0f; // px, upper limit of the node size
    float node_min_size = 2.0f; // px, nodes smaller than this fade out
    float edge_width = 1.0f;    // px (needs the wideLines device feature for > 1)

    std::array<float, 4> background = {0.05f, 0.05f, 0.05f, 1.0f};
    std::array<float, 4> surface_color = {0.80f, 0.80f, 0.82f, 1.0f}; // "Solid Color" coloring
    float surface_opacity = 1.0f;                                     // < 1: transparent surfaces (look into cavities)
    std::array<float, 4> edge_color = {0.0f, 0.0f, 0.0f, 1.0f};       // edges drawn on top of the surface
    std::array<float, 4> wireframe_color = {0.85f, 0.85f, 0.85f, 1.0f}; // edges when the surface is hidden
    std::array<float, 4> node_color = {1.0f, 1.0f, 0.0f, 1.0f};

    // Gap actually used for rendering this frame (animated).
    float explode_value() const
    {
        return explode.value;
    }
    bool exploded() const
    {
        return explode.value > 0.0f;
    }
};

} // namespace mesh_tools::viewer

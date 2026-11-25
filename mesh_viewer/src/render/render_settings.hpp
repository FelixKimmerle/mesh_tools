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

// Id labels in the viewport (labels/id_labels.hpp). Each entity kind has its
// own shape: node ids inside the node circle, edge ids in a box with two
// triangles pointing along the edge, face ids at the face center. A label is only shown when its shape fits on its
// entity at a readable font size; near the mouse (and pinned lenses) labels are
// magnified.
struct IdLabelSettings
{
    enum class Scope
    {
        Lens,       // only inside the lenses (mouse + pinned ones)
        Everywhere, // wherever readable in the whole view
    };

    bool nodes = false; // node ids (point index)
    bool edges = false; // edge ids (MeshTopology)
    bool faces = false; // face ids (MeshTopology)

    Scope scope = Scope::Lens;
    float radius = 220.0f;        // lens radius in px: no labels outside (Scope::Lens)
    float font_size = 13.0f;      // normal label font size in px
    float min_font_size = 8.0f;   // smaller labels are not shown (not readable)
    float magnification = 1.8f;   // font size factor at a lens center
    float border_scale = 0.6f;    // font size factor at the lens border (labels shrink towards it)
    bool edge_aligned = true;     // edge labels rotated along the edge (false: aligned with the screen)
    int max_labels = 800;         // upper limit per frame (closest to a lens center win)
    bool occlusion = true;        // hide labels of hidden entities (always off for transparent surfaces)
    bool face_background = false; // dark box behind face ids

    bool any() const
    {
        return nodes || edges || faces;
    }
    // Edge / face ids need the mesh topology (built in the background).
    bool needs_topology() const
    {
        return edges || faces;
    }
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
    IdLabelSettings labels;

    // Nodes are sized in world space (a fraction of the mean edge length), so they
    // scale with zooming like the elements; clamped to node_max_size and faded out below
    // node_min_size so dense meshes don't drown in nodes when zoomed out.
    float node_scale = 0.25f;   // node diameter / mean edge length
    float node_max_size = 8.0f; // px, upper limit of the node size
    float node_min_size = 2.0f; // px, nodes smaller than this fade out
    float edge_width = 1.0f;    // px (needs the wideLines device feature for > 1)
    // Edges shorter than this on screen fade out (fully gone at half of it), so dense
    // meshes don't turn into a black mass of lines when zoomed out (edges of 1-3 px
    // already cover the surface; also halves the edge cost then). 0: all edges.
    // Not applied without the surface (wireframe).
    float edge_min_length = 4.0f; // px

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

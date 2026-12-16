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
        {
            return false;
        }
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

// Id labels in the viewport (labels/id_labels.hpp).
//   SelectionAndHover: labels selected cells (whole 3D element) plus the single
//                      hovered surface face or whole element under the mouse.
//   SelectionOnly:     labels selected cells only (zero work on mouse move).
//   Everywhere:        camera-only zoomed-in labels (zero work on mouse move).
struct IdLabelSettings
{
    enum class Scope
    {
        SelectionAndHover,
        SelectionOnly,
        Everywhere,
    };

    enum class Target
    {
        SurfaceFace,  // single hit surface face (e.g. 1 triangle)
        WholeElement, // full owning 3D element (e.g. all 4 faces/6 edges/4 nodes of a tet)
    };

    bool nodes = false;    // node ids (point index)
    bool edges = false;    // edge ids (MeshTopology)
    bool faces = false;    // face ids (MeshTopology)
    bool elements = false; // element / cell ids (MeshTopology)

    Scope scope = Scope::SelectionOnly;
    Target hover_target = Target::SurfaceFace;
    float font_size = 19.0f;     // crisp fixed label font size in px (readable on 1080p and WQHD)
    bool edge_aligned = true;    // edge labels rotated along the edge (false: upright pill)
    int max_labels = 400;        // upper limit per frame in Everywhere / large selections
    bool occlusion = true;       // hide occluded labels in Everywhere mode (off for transparent)

    bool any() const
    {
        return nodes || edges || faces || elements;
    }
    // Edge / face / element ids need the mesh topology (built in the background).
    bool needs_topology() const
    {
        return edges || faces || elements;
    }
};

// Where the color legends (scalar bars) go.
enum class LegendPlacement
{
    Side,              // a strip beside the 3D view: never covers the mesh
    Overlay,           // over the 3D view, bottom right
    Hidden,
    OverlayTopRight,   // over the 3D view, top right
    OverlayTopLeft,    // over the 3D view, top left
    OverlayBottomLeft, // over the 3D view, bottom left
};

inline bool is_overlay_legend(LegendPlacement p)
{
    return p == LegendPlacement::Overlay || p == LegendPlacement::OverlayTopRight ||
           p == LegendPlacement::OverlayTopLeft || p == LegendPlacement::OverlayBottomLeft;
}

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
    // Tint surface faces seen from behind (their normal points away from the camera): on a
    // closed surface with outward normals none is visible from outside, so tinted faces show
    // flipped cells (e.g. a wrongly oriented BEM boundary).
    bool tint_back_faces = true; // faces seen from behind tinted (orientation check)
    LegendPlacement legend = LegendPlacement::Overlay;

    ExplodeControl explode;
    IdLabelSettings labels;

    // Nodes are sized in world space (a fraction of their element's edge length), so they
    // scale with zooming like the elements; clamped to node_max_size and faded out below
    // node_min_size so dense meshes don't drown in nodes when zoomed out.
    float node_scale = 0.25f;   // node diameter / edge length of its element
    float node_max_size = 8.0f; // px, upper limit of the node size
    float node_min_size = 2.0f; // px, nodes smaller than this fade out
    float edge_width = 1.5f;    // px (needs the wideLines device feature for > 1)
    // Edges shorter than this on screen fade out (fully gone at half of it), so dense
    // meshes don't turn into a black mass of lines when zoomed out (also halves the edge
    // cost then). Above it, dense edges are drawn fainter, as thinner lines, so they never
    // darken more than ~30 % of the surface (edge_fade.glsl). 0: all edges, opaque.
    // Not applied without the surface (wireframe).
    float edge_min_length = 6.0f; // px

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

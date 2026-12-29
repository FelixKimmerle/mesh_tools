#pragma once

#include "camera.hpp"
#include "mesh_geometry.hpp"
#include "vulkan/pipeline.hpp"

#include <array>
#include <cstddef>

namespace mesh_tools::viewer
{

// Vulkan vertex input layouts of the explicit render vertices
// (SurfaceVertex / WireVertex, see render/mesh_geometry.hpp).

// SurfaceVertex: position, normal, cell center, block index (locations 0..3).
inline VertexInputLayout surface_vertex_layout()
{
    return {{{0, sizeof(SurfaceVertex), VK_VERTEX_INPUT_RATE_VERTEX}},
            {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(SurfaceVertex, position)},
             {1, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(SurfaceVertex, normal)},
             {2, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(SurfaceVertex, center)},
             {3, 0, VK_FORMAT_R32_UINT, offsetof(SurfaceVertex, block)}}};
}

// SurfaceVertex position and cell center only (locations 0 and 2), for shaders that
// need nothing else (selection highlight).
inline VertexInputLayout surface_position_layout()
{
    return {{{0, sizeof(SurfaceVertex), VK_VERTEX_INPUT_RATE_VERTEX}},
            {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(SurfaceVertex, position)},
             {2, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(SurfaceVertex, center)}}};
}

// Plus binding 1: one float scalar per vertex (location 4) for color mapping.
inline VertexInputLayout surface_vertex_layout_with_scalars()
{
    VertexInputLayout l = surface_vertex_layout();
    l.bindings.push_back({1, sizeof(float), VK_VERTEX_INPUT_RATE_VERTEX});
    l.attributes.push_back({4, 1, VK_FORMAT_R32_SFLOAT, 0});
    return l;
}

// DisplayVertex (locations 0 and 1), plus binding 1: one float scalar per vertex (location 4).
inline VertexInputLayout display_surface_layout()
{
    return {{{0, sizeof(DisplayVertex), VK_VERTEX_INPUT_RATE_VERTEX}, {1, sizeof(float), VK_VERTEX_INPUT_RATE_VERTEX}},
            {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(DisplayVertex, position)},
             {1, 0, VK_FORMAT_R16G16_SNORM, offsetof(DisplayVertex, normal)},
             {4, 1, VK_FORMAT_R32_SFLOAT, 0}}};
}

// WireVertex of nodes: position, cell center.
inline VertexInputLayout wire_vertex_layout()
{
    return {{{0, sizeof(WireVertex), VK_VERTEX_INPUT_RATE_VERTEX}},
            {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(WireVertex, position)},
             {1, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(WireVertex, center)}}};
}

// WireVertex of edges: plus the other end of the edge (location 2).
inline VertexInputLayout edge_vertex_layout()
{
    VertexInputLayout l = wire_vertex_layout();
    l.attributes.push_back({2, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(WireVertex, other)});
    return l;
}

// WireVertex pairs, one line per instance: its two ends.
inline VertexInputLayout line_vertex_layout()
{
    return {{{0, 2 * sizeof(WireVertex), VK_VERTEX_INPUT_RATE_INSTANCE}},
            {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(WireVertex, position)},
             {1, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(WireVertex, other)}}};
}

// What surfaces and glyphs are lit by.
struct Light
{
    Eigen::Vector3f towards = Eigen::Vector3f::UnitZ(); // direction to it, scene
    // False: a headlight, what faces the viewer is bright. True: it stays where it is when the viewer looks elsewhere;
    // sides turned away from it are darker, but still tell their shape.
    bool in_room = false;
};

// Push constants shared by all mesh pipelines (<= 128 bytes, the guaranteed minimum).
// Must match the `push_constant` block in `shaders/draw_push.glsl`.
//
// Per-pass field packing:
//   Common:  to_picture, depth.x = ToPicture (camera.hpp), params.x = shrink (1 = none)
//   Surface: light_dir = (model_light.xyz, opacity), color = solid surface color,
//            params.z = bit flags (1 = lighting, 2 = back-face tint, 4 = one value per face, 8 = Light::in_room),
//            params.w = >= 0 color map row | -1 block colors | -2 solid color,
//            depth.y = pixel size at eye depth 1, depth.zw = (range_min, 1 / span)
//   Edges:   color = edge/wireframe color, params.y = min screen length fade (px, 0 = off),
//            params.z = line width (px, dense edges fade like a thinner line),
//            depth.y = camera pull (marks only), depth.zw = half viewport size (px),
//            light_dir = (point between the eyes in model space, pixels at depth 1 squared), w = 0: not in a headset
//   Smooth lines: light_dir.xyz = background color, color = (rgb, opacity in light), params.z = width (px),
//            depth.zw = half viewport size (px)
//   Nodes:   color = node color, params.y = max point size (px),
//            depth.y = camera pull, depth.z = diameter / element size * px_per_world (0 = fixed), depth.w = min fade
//            size (px)
struct DrawPushConstants
{
    std::array<float, 16> to_picture; // ToPicture::rows
    std::array<float, 4> light_dir; // xyz: direction towards the light in model space, w: surface opacity
    std::array<float, 4> color;     // uniform color for edges / points / solid-colored surfaces
    std::array<float, 4> params;    // see per-pass layout above
    std::array<float, 4> depth;     // see per-pass layout above
};
static_assert(sizeof(DrawPushConstants) <= 128);

inline void set_place(DrawPushConstants& pc, const ToPicture& place)
{
    pc.to_picture = place.rows;
    pc.depth[0] = place.depth_offset;
}

} // namespace mesh_tools::viewer

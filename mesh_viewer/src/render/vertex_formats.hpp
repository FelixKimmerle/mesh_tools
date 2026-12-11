#pragma once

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

// Push constants shared by all mesh pipelines (<= 128 bytes, the guaranteed minimum).
// Must match the `push_constant` block in the shaders.
struct DrawPushConstants
{
    std::array<float, 16> mvp;      // column-major
    std::array<float, 4> light_dir; // xyz: direction towards the light in model space, w: surface opacity
    std::array<float, 4> color;     // uniform color for edges / points / solid-colored surfaces
    std::array<float, 4> params;    // x: shrink factor (1 = none), y: point size (edges: fade-out length px),
                                 // z: lighting on/off, w: surface color: >= 0 color map row, -1 block colors, -2 solid
    std::array<float, 4> depth; // x: projection(2,3) (z offset term), y: pull towards camera (fraction of distance;
                                //     surfaces: pixel size at eye depth 1),
                                // zw: scalar range (surface): z = min, w = 1 / (max - min)
                                //     nodes: z = node diameter in px at eye depth 1 (0: fixed size), w = fade size px
                                //     edges: zw = half the viewport size in px
};
static_assert(sizeof(DrawPushConstants) <= 128);

} // namespace mesh_tools::viewer

#pragma once

#include "core/mesh_types.hpp"
#include "topology/extraction.hpp"

#include <Eigen/Dense>
#include <array>
#include <cstdint>
#include <span>
#include <vector>

namespace mesh_tools::proc
{

// Triangles of one small polygon, as indices into the polygon loop.
struct LocalTriangulation
{
    uint8_t count = 0;
    std::array<std::array<uint8_t, 3>, max_face_nodes - 2> triangles{};
};

// Triangulates a polygon loop of up to max_face_nodes nodes, preserving the
// loop orientation:
//   triangle -> itself
//   quad     -> two triangles, split along the shorter diagonal (better shaped
//               triangles and a more faithful look for warped quads)
LocalTriangulation triangulate_loop(std::span<const Eigen::Vector3d> loop);

// Same as triangulate_loop() for a face of `mesh`.
LocalTriangulation triangulate_face(const Mesh64& mesh, const Face& face);

// Fan triangulation for convex polygons of arbitrary size (n >= 3), as indices
// into the loop. Intended for future polygon cell support.
std::vector<std::array<uint32_t, 3>> triangulate_convex_polygon(size_t num_nodes);

// Returns a copy of `mesh` where every quad block is replaced by a triangle
// block (each quad split into two triangles along its shorter diagonal).
// Cell data of split blocks is repeated for both triangles. All other blocks,
// point data and field data are copied unchanged.
Mesh64 triangulate(const Mesh64& mesh);

} // namespace mesh_tools::proc

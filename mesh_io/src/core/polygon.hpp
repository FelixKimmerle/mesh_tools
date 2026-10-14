#pragma once

#include <array>
#include <span>
#include <vector>

namespace mesh_tools
{

// Triangulates a simple polygon (convex or concave, planar or slightly warped)
// given as a closed loop of 3D points, using ear clipping in the polygon's
// best-fit plane (Newell normal).
//
// Returns triangles as indices into `loop`, oriented like the loop. For n < 3
// the result is empty; degenerate (zero-area) polygons fall back to a fan.
// Runs in O(n^2), which is fine for the small polygons found in meshes.
std::vector<std::array<int, 3>> triangulate_polygon(std::span<const std::array<double, 3>> loop);

} // namespace mesh_tools

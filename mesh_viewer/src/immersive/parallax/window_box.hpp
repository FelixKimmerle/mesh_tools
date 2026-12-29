#pragma once

#include "render/mesh_geometry.hpp"
#include "room.hpp"

#include <Eigen/Dense>

#include <vector>

namespace mesh_tools::viewer::parallax
{

// A grid box behind a window as wide and high as the window: x, y in -0.5..0.5, z from 0 (the
// window) to -1 (the back). Pairs of vertices, one line each.
std::vector<WireVertex> window_box_lines(int cells_across = 8, int cells_deep = 6);

// Places window_box_lines() in the scene, behind the window of `camera` (which has one), deep enough
// for the whole scene.
Eigen::Matrix4f window_box_model(const Camera& camera, float aspect);

} // namespace mesh_tools::viewer::parallax

#pragma once

#include "core/mesh_types.hpp"
#include "core/topology/extraction.hpp"
#include "render/mesh_geometry.hpp"

#include <Eigen/Dense>
#include <array>
#include <cstddef>

namespace mesh_tools::viewer
{

// Converts a mesh into renderable geometry using the mesh_proc topology tools.
//
//   TopologyMode::Boundary - the outer surface; shared edges / nodes once.
//                            Cheap, used for normal display.
//   TopologyMode::PerCell  - every face / edge / node of every cell, each
//                            carrying its cell center. Needed for the exploded
//                            view, where interior faces become visible.
//
// Faces are triangulated (quads split along the shorter diagonal), get a flat
// normal (oriented away from the owning 3D cell) and the color of their block.
// All positions are stored relative to `origin` (float precision for meshes
// far away from the coordinate origin); place the object with a model matrix.
MeshGeometry build_geometry(const proc::Mesh64& mesh, proc::TopologyMode mode, const Eigen::Vector3d& origin);

// Distinct display color per cell block.
std::array<float, 3> block_color(size_t block_index);

} // namespace mesh_tools::viewer

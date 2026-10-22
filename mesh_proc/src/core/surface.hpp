#pragma once

#include "core/mesh_types.hpp"

namespace mesh_tools::proc
{

// Extracts the outer surface ("skin") of a mesh as a new surface mesh.
//
// Uses extract_boundary_faces(): unshared faces of 3D cells plus all 2D cells.
// The result has at most two cell blocks, "boundary_triangles" and
// "boundary_quads". Points and point data are copied unchanged (unused points
// are kept so point ids stay valid). Every output cell carries two int64 cell
// fields that reference its origin:
//   "original_block_id" - index of the source cell block
//   "original_cell_id"  - index of the source cell within that block
Mesh64 extract_surface(const Mesh64& mesh);

// Every face of every 2D / 3D cell as a surface mesh (interior faces once per
// adjacent cell, e.g. for an exploded view), with the same blocks and
// "original_*" cell fields as extract_surface().
Mesh64 extract_cell_surfaces(const Mesh64& mesh);

} // namespace mesh_tools::proc

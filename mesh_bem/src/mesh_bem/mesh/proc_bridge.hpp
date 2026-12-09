#pragma once
// The bridge between mesh_bem's solver mesh (bem::Mesh: flat cells in cyclic node order, the
// form the quadrature loops want) and mesh_proc's Mesh64, where the mesh math lives
// (generators, surface operations, oriented topology, cohomology; see
// docs/mesh_bem_integration.md). Conversions are exact and deterministic:
//   to_mesh64:   one block per cell type (line, triangle, quad), cells of a type in mesh order,
//                quads in mesh_io prism order, the domains as int32 cell data dom_minus / dom_plus;
//   from_mesh64: the reverse (dim 2 for line meshes in the z = 0 plane, else 3).
#include <mesh_bem/mesh/mesh.hpp>

#include <mesh.hpp>

#include <vector>

namespace mesh_tools::bem
{

mesh_tools::Mesh<int64_t, double> to_mesh64(const Mesh& m);
Mesh from_mesh64(const mesh_tools::Mesh<int64_t, double>& m);

// bem cell c is cell cell_elements(m)[c] of to_mesh64(m), in mesh_proc's global numbering.
std::vector<int> cell_elements(const Mesh& m);

} // namespace mesh_tools::bem

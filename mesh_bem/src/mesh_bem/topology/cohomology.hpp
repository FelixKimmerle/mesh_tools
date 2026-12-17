#pragma once
// Homology and cohomology of closed surface meshes: mesh_proc's
// (mesh_proc/src/core/surface/cohomology.hpp, where the method is described) on solver meshes.
// Edge ids are those of build_topology(m), which shares mesh_proc's numbering.
#include <mesh_bem/mesh/topology.hpp>

#include "core/surface/cohomology.hpp"

#include <vector>

namespace mesh_tools::bem
{

using proc::Cochain;
using proc::EdgeLoop;
using proc::loop_chain;
using proc::LoopClassification;
using proc::period;
using proc::SurfaceCohomology;

// generators and dual cochains (combinatorial); all components of `m` must be closed
SurfaceCohomology surface_cohomology(const Mesh& m, const Topology& t);
// inside / outside-bounding combinations and current fields of `c` (geometric: linking
// numbers); normals must point out of the solids
LoopClassification classify_loops(const Mesh& m, const Topology& t, const SurfaceCohomology& c);

// exact linking number of two closed polygons
double linking_number(const std::vector<Vec3>& a, const std::vector<Vec3>& b);

// node positions of a loop pushed along the area weighted vertex normals by `offset`
// (relative to the local mean edge length)
std::vector<Vec3> pushed_loop(const Mesh& m, const Topology& t, const EdgeLoop& l, double offset);
// the same for several loops, converting the mesh to mesh_proc once
std::vector<std::vector<Vec3>> pushed_loops(const Mesh& m, const std::vector<EdgeLoop>& loops, double offset);

} // namespace mesh_tools::bem

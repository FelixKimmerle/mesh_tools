#pragma once
// Homology and cohomology of closed surface meshes, without a volume mesh.
//
// A closed orientable surface of genus g has 2g independent non-contractible loops
// (first homology). For a surface bounding a solid (a conductor) exactly g of them bound
// a disk-like surface inside the solid ("meridians", around which current can flow), the
// other g bound outside it ("longitudes", they link the hole). Which is which is a
// property of the embedding in R^3, not of the surface; we decide it with linking numbers
// of slightly pushed-off copies of the loops:
//
//   L_ij = lk(gamma_i pushed inside, gamma_j pushed outside)
//   inside-bounding loops  = left null space of L   (x^T L = 0)
//   outside-bounding loops = right null space of L  (L y = 0)
//
// (A loop bounding inside, pushed inside, spans a surface inside the solid that no
// outside loop can cross.) Linking numbers of polygons are computed exactly with the
// solid angle formula of Klenin & Langowski (Biopolymers 2000).
//
// Cohomology: closed edge cochains z (sum over the edges of every face = 0) that are not
// gradients. The tree–cotree construction (Eppstein, SODA 2003) gives 2g "leftover"
// edges; their loops form a homology basis and the dual cochains z_i with
// z_i(loop_j) = delta_ij are built by peeling the dual tree.
//
// Two steps:
//   surface_cohomology: loops and dual cochains. Purely combinatorial (connectivity and
//     orientation); cannot fail on a closed, consistently oriented, manifold surface.
//   classify_loops: which combinations bound inside / outside, and the current fields.
//     Depends on the embedding (the same mesh with other coordinates can swap the roles
//     of meridians and longitudes), so it uses the geometry and can fail.
//
#include "core/mesh_types.hpp"
#include "core/surface/surface_topology.hpp"

#include <Eigen/Dense>

#include <vector>

namespace mesh_tools::proc
{

struct EdgeLoop
{
    std::vector<int64_t> edges; // edge ids (SurfaceTopology) in traversal order
    std::vector<int> orient;    // +1: traversed n0 -> n1
    std::vector<int64_t> nodes; // node sequence (closed: nodes.size() == edges.size())
};

struct Cochain
{
    std::vector<double> value; // per edge of the topology
};

struct SurfaceCohomology
{
    int genus = 0;                    // total over all components
    std::vector<EdgeLoop> generators; // 2g loops (tree–cotree)
    std::vector<Cochain> dual;        // z_i with z_i(generator_j) = delta_ij
};

// the surface must be closed, manifold and consistently oriented (every component)
SurfaceCohomology surface_cohomology(const SurfaceTopology& t);

struct LoopClassification
{
    std::vector<std::vector<int>> linking; // L_ij = lk(generator_i pushed inside, generator_j pushed outside)
    // classified integer combinations of the generators (g each)
    std::vector<std::vector<int>> inside_bounding;  // "meridians": current loops
    std::vector<std::vector<int>> outside_bounding; // "longitudes": Faraday loops
    // loops of the classified combinations as edge chains (coefficients per edge)
    std::vector<Cochain> inside_chains, outside_chains;
    // cohomology fields for the air: closed cochains Z_a with
    //   Z_a(inside_bounding_b) = delta_ab,  Z_a(outside_bounding_c) = 0
    std::vector<Cochain> current_fields;
};

// classifies the generators of `c` (= surface_cohomology(t)) by linking numbers of pushed-off
// copies; normals must point out of the solids. Throws if the linking matrix is not that of an
// embedded surface (pushed copies crossing the surface: thin walls, sharp edges)
LoopClassification classify_loops(const Mesh64& m, const SurfaceTopology& t, const SurfaceCohomology& c);

// period of a cochain on a chain (sum over edges of coefficient * value)
double period(const Cochain& z, const Cochain& chain);
// a loop as a chain (coefficient per edge)
Cochain loop_chain(const EdgeLoop& l, size_t nedges);

// exact linking number of two closed polygons
double linking_number(const std::vector<Eigen::Vector3d>& a, const std::vector<Eigen::Vector3d>& b);

// node positions of a loop pushed along the area weighted vertex normals by `offset`
// (relative to the local mean edge length)
std::vector<Eigen::Vector3d> pushed_loop(const Mesh64& m, const SurfaceTopology& t, const EdgeLoop& l, double offset);

} // namespace mesh_tools::proc

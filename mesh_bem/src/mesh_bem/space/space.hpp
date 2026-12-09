#pragma once
// Discrete function spaces on (a subset of) the cells of a boundary mesh.
//
//   P0   piecewise constant, one dof per cell
//   P1   continuous piecewise linear / bilinear, one dof per node
//   RWG  lowest order Raviart–Thomas (div-conforming, RWG on triangles), one dof per
//        interior edge; the dof is the flux through the edge (no edge length scaling),
//        positive from the cell traversing the edge n0->n1 (n0 < n1) to the other one.
//
// A space can be restricted to a set of cells (e.g. the boundary of one domain); then
// `parent_id` maps its dofs to node / edge / cell ids of the full mesh, which is how
// operators on different domain boundaries are glued into one system.
#include <mesh_bem/mesh/topology.hpp>

#include <memory>
#include <string>

namespace mesh_tools::bem
{

enum class SpaceKind
{
    P0,
    P1,
    RWG
};

std::string to_string(SpaceKind k);
SpaceKind space_kind_from_string(const std::string& s);

struct Space
{
    MeshPtr mesh;
    std::shared_ptr<const Topology> topo;
    SpaceKind kind = SpaceKind::P0;
    int ndofs = 0;
    std::vector<int> cells;                   // cells carrying the space
    std::vector<int> slot_of_cell;            // mesh cell -> index in `cells` or -1
    std::vector<std::array<int, 4>> dofs;     // per slot: local basis -> dof (-1: none)
    std::vector<std::array<double, 4>> signs; // per slot: sign of the local basis
    CSR dof_slots;                            // dof -> slots
    std::vector<int> parent_id;               // dof -> node / edge / cell id of the mesh
    std::vector<Vec3> dof_points;             // representative point per dof (clustering)
    std::vector<double> dof_radius;           // radius of the dof support around it

    int nlocal(int slot) const;
    bool is_vector() const
    {
        return kind == SpaceKind::RWG;
    }
};

using SpacePtr = std::shared_ptr<const Space>;

// cells empty: all cells. For RWG, edges on the boundary of the cell set get no dof.
SpacePtr make_space(MeshPtr mesh, SpaceKind kind, std::vector<int> cells = {},
                    std::shared_ptr<const Topology> topo = nullptr);

} // namespace mesh_tools::bem

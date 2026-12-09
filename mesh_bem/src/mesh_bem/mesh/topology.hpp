#pragma once
// Combinatorial topology of a boundary mesh: unique edges (3D) with orientations,
// cell / node adjacency, connected components, Euler characteristic and genus.
//
// Computed by mesh_proc (mesh_proc/src/core/surface/surface_topology.hpp, with the edge ids of
// its MeshTopology) and laid out here per solver cell: the arrays the spaces and solvers index.
#include "mesh.hpp"

#include <span>
#include <vector>

namespace mesh_tools::bem
{

struct CSR
{
    std::vector<int> offsets{0};
    std::vector<int> items;
    size_t size() const
    {
        return offsets.size() - 1;
    }
    std::span<const int> operator[](size_t i) const
    {
        return {items.data() + offsets[i], items.data() + offsets[i + 1]};
    }
};

struct Topology
{
    // 3D surfaces: edges (n0 < n1). 2D curves: the "edges" are the nodes themselves.
    std::vector<std::array<int, 2>> edges;
    // per cell: local edge k -> global edge, and +1 if the cell traverses the edge from
    // n0 to n1 (local edge k runs from local vertex k to k+1)
    std::vector<std::array<int, 4>> cell_edges;
    std::vector<std::array<signed char, 4>> cell_edge_sign;
    CSR edge_cells;
    CSR node_cells;
    std::vector<int> component; // per cell
    int num_components = 0;
    std::vector<int> boundary_edges; // edges with exactly one cell
    std::vector<int> nonmanifold_edges;
    bool consistently_oriented = true; // every interior edge traversed in opposite directions
};

Topology build_topology(const Mesh& m);

// V - E + F per component (3D); for closed orientable surfaces genus = 1 - chi/2
struct ComponentInfo
{
    int cells = 0, nodes = 0, edges = 0, boundary_edges = 0;
    int euler = 0;
    int genus = 0; // valid for closed components
    bool closed = true;
};
std::vector<ComponentInfo> component_info(const Mesh& m, const Topology& t);

// Sparse signed incidence matrices (as triplets), D1: edges -> nodes (edge = n1 - n0),
// D2: cells -> edges. D1 * D2^T... i.e. the boundary of the boundary vanishes.
struct Incidence
{
    std::vector<int> row, col;
    std::vector<double> val;
    int rows = 0, cols = 0;
};
Incidence edge_node_incidence(const Mesh& m, const Topology& t); // rows: edges, cols: nodes (d0 = grad)
Incidence cell_edge_incidence(const Mesh& m, const Topology& t); // rows: cells, cols: edges (d1 = curl)

} // namespace mesh_tools::bem

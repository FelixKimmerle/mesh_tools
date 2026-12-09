#pragma once

// Oriented combinatorial topology of a surface mesh (see surface_mesh.hpp): the facets of the
// cells with orientation signs, cell / node adjacency, connected components, Euler
// characteristic and genus, boundary and non-manifold facets, and the signed incidence matrices.
//
// The facets of the cells are
//   surfaces (triangles / quads): the edges, with the ids of MeshTopology, oriented from the
//                                 lower to the higher node id;
//   curves (lines):               the nodes; "edge" i is node i ({i, i}), every node of the mesh.
// Local facet k of a cell runs from loop node k to k + 1 (surfaces); for a line, facet 0 is
// its start (sign -1) and facet 1 its end (sign +1): the boundary of the oriented segment.
// Cells are numbered globally over the blocks, like MeshTopology's elements.

#include "core/mesh_types.hpp"
#include "core/surface/surface_mesh.hpp"

#include <array>
#include <cstdint>
#include <span>
#include <vector>

namespace mesh_tools::proc
{

// A relation in compressed rows: the items of row i are items[offsets[i] .. offsets[i + 1]).
struct Csr
{
    std::vector<int64_t> offsets{0};
    std::vector<int64_t> items;
    size_t size() const
    {
        return offsets.size() - 1;
    }
    std::span<const int64_t> operator[](size_t i) const
    {
        return {items.data() + offsets[i], items.data() + offsets[i + 1]};
    }
};

struct SurfaceTopology
{
    int dim = 3;                                       // 3: surfaces in space, 2: curves
    size_t num_nodes = 0;                              // points of the mesh
    std::vector<CellRef> cells;                        // global cell id -> (block, cell)
    std::vector<CellLoop> loops;                       // per cell, cyclic order
    std::vector<std::array<int64_t, 2>> edges;         // facets: n0 < n1 (curves: {i, i})
    std::vector<std::array<int64_t, 4>> cell_edges;    // local facet k -> facet id (-1: unused)
    std::vector<std::array<int8_t, 4>> cell_edge_sign; // +1: the cell runs along the facet's orientation
    Csr edge_cells;                                    // cells of each facet
    Csr node_cells;                                    // cells of each node
    std::vector<int64_t> component;                    // per cell
    int num_components = 0;
    std::vector<int64_t> boundary_edges;    // facets of exactly one cell
    std::vector<int64_t> nonmanifold_edges; // facets of more than two cells
    bool consistently_oriented = true;      // every interior facet traversed in opposite directions

    size_t num_cells() const
    {
        return cells.size();
    }
};

// Throws if `mesh` is not a surface mesh (surface_dim()).
SurfaceTopology build_surface_topology(const Mesh64& mesh);

// Per connected component: counts, Euler characteristic V - E + F (curves: V - E, 0 when
// closed) and, for closed orientable surfaces, the genus 1 - chi / 2.
struct ComponentInfo
{
    int64_t cells = 0, nodes = 0, edges = 0, boundary_edges = 0;
    int64_t euler = 0;
    int64_t genus = 0; // closed surfaces only
    bool closed = true;
};
std::vector<ComponentInfo> component_info(const SurfaceTopology& t);

// Sparse signed incidence matrices as triplets:
//   edge_node_incidence: rows edges, columns nodes, edge = n1 - n0 (the gradient; surfaces only)
//   cell_edge_incidence: rows cells, columns facets, the signs above (the curl / boundary)
// cell_edge_incidence * edge_node_incidence = 0 for surfaces.
struct Incidence
{
    std::vector<int64_t> row, col;
    std::vector<double> val;
    int64_t rows = 0, cols = 0;
};
Incidence edge_node_incidence(const SurfaceTopology& t);
Incidence cell_edge_incidence(const SurfaceTopology& t);

} // namespace mesh_tools::proc

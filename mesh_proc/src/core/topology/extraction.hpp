#pragma once

#include "core/mesh_types.hpp"
#include "element_topology.hpp"

#include <array>
#include <cstdint>
#include <span>
#include <vector>

namespace mesh_tools::proc
{

// A polygonal face (triangle or quad) in global node ids, plus the cell it
// belongs to. For faces of 3D cells the loop is oriented outward with respect
// to the owning cell (given a non-inverted element).
struct Face
{
    std::array<int64_t, max_face_nodes> nodes{};
    uint8_t num_nodes = 0;
    CellRef cell;

    std::span<const int64_t> loop() const
    {
        return std::span<const int64_t>(nodes.data(), num_nodes);
    }
};

// An edge in global node ids, plus the cell (or face owner) it came from.
struct Edge
{
    std::array<int64_t, 2> nodes{};
    CellRef cell;
};

// A single node reference, plus the cell it came from.
struct Node
{
    int64_t node = 0;
    CellRef cell;
};

// Throws std::runtime_error if a cell block has a malformed connectivity array or
// references a node id outside [0, num_points). The extract_* functions below
// assume a valid mesh; extract_visible_topology() validates first.
void validate_connectivity(const Mesh64& mesh);

// -----------------------------------------------------------------------------
// Faces
// -----------------------------------------------------------------------------

// The outer surface ("skin") of the mesh:
//  * faces of 3D cells that are not shared with another 3D cell
//  * all 2D cells
// When a 2D cell coincides with a boundary face of a 3D cell (typical for
// boundary-condition surface blocks in FE meshes) only the 2D cell is kept, so
// the result contains no coincident duplicate faces. Faces are returned in
// cell order.
std::vector<Face> extract_boundary_faces(const Mesh64& mesh);

// Every face of every 2D / 3D cell, without any de-duplication.
// Interior faces appear once per adjacent cell (needed e.g. for an exploded view).
std::vector<Face> extract_cell_faces(const Mesh64& mesh);

// -----------------------------------------------------------------------------
// Edges
// -----------------------------------------------------------------------------

// Unique edges of the given faces plus all 1D cells (each edge exactly once).
std::vector<Edge> extract_unique_edges(const Mesh64& mesh, std::span<const Face> faces);

// Every edge of every 1D / 2D / 3D cell, per cell (shared edges are repeated).
std::vector<Edge> extract_cell_edges(const Mesh64& mesh);

// -----------------------------------------------------------------------------
// Nodes
// -----------------------------------------------------------------------------

// Unique nodes used by the given faces / edges plus all 0D cells.
std::vector<Node> extract_unique_nodes(const Mesh64& mesh, std::span<const Face> faces, std::span<const Edge> edges);

// Every node of every cell, per cell (shared nodes are repeated).
std::vector<Node> extract_cell_nodes(const Mesh64& mesh);

// -----------------------------------------------------------------------------
// Convenience: everything a renderer needs in one call
// -----------------------------------------------------------------------------

enum class TopologyMode
{
    Boundary, // outer surface, shared entities de-duplicated
    PerCell,  // every cell separately (faces / edges / nodes duplicated per cell)
};

struct VisibleTopology
{
    std::vector<Face> faces;
    std::vector<Edge> edges;
    std::vector<Node> nodes;
};

VisibleTopology extract_visible_topology(const Mesh64& mesh, TopologyMode mode);

} // namespace mesh_tools::proc

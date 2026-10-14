#pragma once

#include "core/mesh_types.hpp"
#include "vertex_formats.hpp"

#include <algorithm>
#include <cstdint>
#include <utility>
#include <vector>

namespace mesh_tools::viewer
{

// The part of a MeshGeometry that belongs to one cell block. Geometry is
// grouped by block, so each block is one contiguous range per primitive type
// and blocks can be shown / hidden individually.
struct BlockRange
{
    uint32_t first_index = 0; // into surface_indices
    uint32_t index_count = 0;
    uint32_t first_edge_vertex = 0; // into edge_vertices
    uint32_t edge_vertex_count = 0;
    uint32_t first_node = 0; // into node_vertices
    uint32_t node_count = 0;
};

// CPU-side render data of one mesh, ready for upload. Built on a worker thread
// (see scene/geometry_builder), uploaded on the main thread (GpuMesh).
struct MeshGeometry
{
    std::vector<SurfaceVertex> surface_vertices;
    std::vector<uint32_t> surface_indices; // triangle list
    std::vector<WireVertex> edge_vertices; // line list (2 vertices per edge)
    std::vector<WireVertex> node_vertices; // point list
    std::vector<BlockRange> blocks;        // one per cell block of the source mesh

    // --- Face bookkeeping (picking, highlighting) ---
    // Faces are stored sorted by (block, cell), so all faces of a cell are contiguous.
    std::vector<proc::CellRef> face_cells;     // owning cell per face
    std::vector<uint32_t> face_first_index;    // first entry in surface_indices per face
    std::vector<uint32_t> surface_vertex_face; // face per surface vertex (GPU id rendering)
    std::vector<uint32_t> surface_vertex_node; // mesh node per surface vertex (coloring by point data)

    size_t face_count() const
    {
        return face_cells.size();
    }
    // Range [first, end) in surface_indices covering faces [face_begin, face_end).
    std::pair<uint32_t, uint32_t> index_range(size_t face_begin, size_t face_end) const
    {
        const uint32_t first = face_begin < face_first_index.size() ? face_first_index[face_begin]
                                                                    : static_cast<uint32_t>(surface_indices.size());
        const uint32_t end = face_end < face_first_index.size() ? face_first_index[face_end]
                                                                : static_cast<uint32_t>(surface_indices.size());
        return {first, end};
    }
    // Faces [begin, end) of one cell (empty if the cell has no displayed face).
    std::pair<size_t, size_t> faces_of_cell(proc::CellRef cell) const;
};

inline std::pair<size_t, size_t> MeshGeometry::faces_of_cell(proc::CellRef cell) const
{
    const auto less = [](const proc::CellRef& a, const proc::CellRef& b) {
        return a.block != b.block ? a.block < b.block : a.cell < b.cell;
    };
    const auto [lo, hi] = std::equal_range(face_cells.begin(), face_cells.end(), cell, less);
    return {size_t(lo - face_cells.begin()), size_t(hi - face_cells.begin())};
}

} // namespace mesh_tools::viewer

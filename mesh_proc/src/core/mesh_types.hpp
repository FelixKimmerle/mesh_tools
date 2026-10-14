#pragma once

#include "mesh.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace mesh_tools::proc
{

// The concrete mesh type the mesh_proc algorithms operate on.
// Convert other meshes with `mesh.cast<int64_t, double>()`.
using Mesh64 = Mesh<int64_t, double>;

// Identifies one cell of a mesh: cell `cell` of cell block `block`.
struct CellRef
{
    uint32_t block = 0;
    uint64_t cell = 0;

    bool operator==(const CellRef&) const = default;
};

inline size_t num_points(const Mesh64& mesh)
{
    return mesh.points.size() / 3;
}

inline size_t num_cells(const Mesh64::CellBlock& block)
{
    const size_t n = block.element_type.num_linear_nodes;
    return n == 0 ? 0 : block.connectivity.size() / n;
}

// Node ids of one cell (a view into the block connectivity).
inline std::span<const int64_t> cell_nodes(const Mesh64::CellBlock& block, uint64_t cell)
{
    const size_t n = block.element_type.num_linear_nodes;
    return std::span<const int64_t>(block.connectivity).subspan(cell * n, n);
}

} // namespace mesh_tools::proc

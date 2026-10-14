#pragma once

#include "core/mesh_types.hpp"

#include <span>

namespace mesh_tools::proc
{

// A mesh made of the given cells only (e.g. the current selection).
//
// The result has the same cell blocks as `mesh` (same indices, names and
// element types; blocks without selected cells stay empty), cells in the
// order given per block, and only the points those cells use (renumbered).
// Point / cell data are not copied. Duplicates in `cells` are kept.
Mesh64 extract_cells(const Mesh64& mesh, std::span<const CellRef> cells);

} // namespace mesh_tools::proc

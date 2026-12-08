#pragma once

// VTK cell types and how they map onto mesh_io element types: node order
// permutations, and the decomposition of compound VTK cells (poly-vertex,
// poly-line, triangle strip, polygon, pentagonal / hexagonal prism) into
// supported elements. Internal to the VTU reader / writer.

#include <element_type.hpp>
#include <polygon.hpp>

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

namespace mesh_tools::io::vtu::detail
{

enum class VTK_ElementType : uint8_t
{
    VERTEX = 1,
    POLY_VERTEX,
    LINE,
    POLY_LINE,
    TRIANGLE,
    TRIANGLE_STRIP,
    POLYGON,
    PIXEL,
    QUAD,
    TETRA,
    VOXEL,
    HEXAHEDRON,
    WEDGE,
    PYRAMID,
    PENTAGONAL_PRISM,
    HEXAGONAL_PRISM,
    END_OF_ENUM,
};

[[nodiscard]] constexpr std::optional<VTK_ElementType> to_vtk_element_type(uint8_t raw_value) noexcept
{
    constexpr uint8_t kMin = static_cast<uint8_t>(VTK_ElementType::VERTEX);
    constexpr uint8_t kMax = static_cast<uint8_t>(VTK_ElementType::END_OF_ENUM) - 1;

    if (raw_value >= kMin && raw_value <= kMax)
    {
        return static_cast<VTK_ElementType>(raw_value);
    }
    return std::nullopt;
}

// The element type of a VTK cell type that maps 1:1 (is_direct_vtk_type()).
[[nodiscard]] ElementType vtk_to_element(VTK_ElementType vtk_type);

// The VTK cell type to write an element type as (PIXEL / VOXEL instead of QUAD /
// HEXAHEDRON with `use_pixel_voxel`). Throws for unsupported element types.
VTK_ElementType element_to_vtk(const ElementType& el, bool use_pixel_voxel);

// Internal node order is defined by generate_primitive_mesh():
//   prism step duplicates the base cell:  [b0..bn, b0+e_z..bn+e_z]
//   quad/hex base in "prism order":       (0,0) (1,0) (0,1) (1,1)
// This matches the VTK PIXEL/VOXEL bit order (x fastest), so only the
// elements VTK walks as a ring (QUAD/PYRAMID/HEXAHEDRON) need a permutation.
// All non-identity entries are involutions -> one table for both directions.
std::span<const int> get_vtk_permutation(VTK_ElementType vtk_type);

// Types that map 1:1 onto one of our element types (possibly permuted).
// Everything else is a compound type that must be decomposed.
constexpr bool is_direct_vtk_type(VTK_ElementType t)
{
    switch (t)
    {
    case VTK_ElementType::VERTEX:
    case VTK_ElementType::LINE:
    case VTK_ElementType::TRIANGLE:
    case VTK_ElementType::PIXEL:
    case VTK_ElementType::QUAD:
    case VTK_ElementType::TETRA:
    case VTK_ElementType::VOXEL:
    case VTK_ElementType::HEXAHEDRON:
    case VTK_ElementType::WEDGE:
    case VTK_ElementType::PYRAMID:
        return true;
    default:
        return false;
    }
}

// Decomposition of one compound VTK cell into cells of a supported element
// type. Child node indices are 0-based within the parent cell's slice of
// the connectivity array, already in our internal node order.
struct DecomposedCell
{
    ElementType element;
    std::vector<std::vector<int64_t>> children;
};

// Decomposes a compound VTK cell (except POLYGON, see decompose_polygon()).
DecomposedCell decompose_vtk_cell(VTK_ElementType t, size_t n_in);

// Triangulates a VTK_POLYGON (any number of nodes, convex or concave) by ear
// clipping in its plane. `node_coords(k)` returns the coordinates of the k-th
// node of the cell.
template <typename NodeCoords> DecomposedCell decompose_polygon(size_t n_in, NodeCoords&& node_coords)
{
    if (n_in < 3)
    {
        throw std::runtime_error("VTK_POLYGON needs at least 3 points.");
    }
    std::vector<std::array<double, 3>> loop(n_in);
    for (size_t k = 0; k < n_in; ++k)
    {
        loop[k] = node_coords(k);
    }
    DecomposedCell d{elements::Triangle, {}};
    for (const auto& t : triangulate_polygon(loop))
    {
        d.children.push_back({t[0], t[1], t[2]});
    }
    return d;
}

// Human readable names of VTK cell types we do not support (for messages).
std::string vtk_cell_type_name(uint8_t id);

} // namespace mesh_tools::io::vtu::detail

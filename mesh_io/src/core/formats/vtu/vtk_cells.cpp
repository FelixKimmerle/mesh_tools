#include "vtk_cells.hpp"

#include <format>
#include <utility>

namespace mesh_tools::io::vtu::detail
{

[[nodiscard]] ElementType vtk_to_element(VTK_ElementType vtk_type)
{
    using namespace elements;
    switch (vtk_type)
    {
    case VTK_ElementType::VERTEX:
        return Point;
    case VTK_ElementType::LINE:
        return Line;
    case VTK_ElementType::TRIANGLE:
        return Triangle;
    case VTK_ElementType::QUAD:
    case VTK_ElementType::PIXEL:
        return Quad;
    case VTK_ElementType::TETRA:
        return Tet;
    case VTK_ElementType::HEXAHEDRON:
    case VTK_ElementType::VOXEL:
        return Hex;
    case VTK_ElementType::WEDGE:
        return Wedge;
    case VTK_ElementType::PYRAMID:
        return Pyramid;
    default:
        throw std::runtime_error(std::format("Unsupported VTK cell type: {}", std::to_underlying(vtk_type)));
    }
}

VTK_ElementType element_to_vtk(const ElementType& el, bool use_pixel_voxel)
{
    using namespace elements;
    if (el.order == 1)
    {
        if (el.dim == 0)
        {
            return VTK_ElementType::VERTEX;
        }
        if (el.dim == 1)
        {
            return VTK_ElementType::LINE;
        }
        if (el.dim == 2)
        {
            if (el.topology_bits == Triangle.topology_bits)
            {
                return VTK_ElementType::TRIANGLE;
            }
            if (el.topology_bits == Quad.topology_bits)
            {
                return use_pixel_voxel ? VTK_ElementType::PIXEL : VTK_ElementType::QUAD;
            }
        }
        if (el.dim == 3)
        {
            if (el.topology_bits == Tet.topology_bits)
            {
                return VTK_ElementType::TETRA;
            }
            if (el.topology_bits == Pyramid.topology_bits)
            {
                return VTK_ElementType::PYRAMID;
            }
            if (el.topology_bits == Wedge.topology_bits)
            {
                return VTK_ElementType::WEDGE;
            }
            if (el.topology_bits == Hex.topology_bits)
            {
                return use_pixel_voxel ? VTK_ElementType::VOXEL : VTK_ElementType::HEXAHEDRON;
            }
        }
    }
    throw std::runtime_error(std::format("Unsupported ElementType for VTU export: {}", el.get_friendly_name()));
}

std::span<const int> get_vtk_permutation(VTK_ElementType vtk_type)
{
    switch (vtk_type)
    {
    case VTK_ElementType::QUAD:
        return to_vtk_order(elements::Quad);
    case VTK_ElementType::PYRAMID:
        return to_vtk_order(elements::Pyramid);
    case VTK_ElementType::HEXAHEDRON:
        return to_vtk_order(elements::Hex);
    default:
        return {}; // VERTEX, LINE, TRIANGLE, TETRA, WEDGE, PIXEL, VOXEL: identity
    }
}

DecomposedCell decompose_vtk_cell(VTK_ElementType t, size_t n_in)
{
    using namespace elements;
    switch (t)
    {
    case VTK_ElementType::POLY_VERTEX: {
        DecomposedCell d{Point, {}};
        d.children.reserve(n_in);
        for (size_t k = 0; k < n_in; ++k)
        {
            d.children.push_back({static_cast<int64_t>(k)});
        }
        return d;
    }
    case VTK_ElementType::POLY_LINE: {
        if (n_in < 2)
        {
            throw std::runtime_error("VTK_POLY_LINE needs at least 2 points.");
        }
        DecomposedCell d{Line, {}};
        d.children.reserve(n_in - 1);
        for (size_t k = 0; k + 1 < n_in; ++k)
        {
            d.children.push_back({static_cast<int64_t>(k), static_cast<int64_t>(k + 1)});
        }
        return d;
    }
    case VTK_ElementType::TRIANGLE_STRIP: {
        if (n_in < 3)
        {
            throw std::runtime_error("VTK_TRIANGLE_STRIP needs at least 3 points.");
        }
        DecomposedCell d{Triangle, {}};
        d.children.reserve(n_in - 2);
        for (size_t k = 0; k + 2 < n_in; ++k)
        {
            // The first two nodes alternate so all triangles keep the same
            // winding along the strip.
            if (k % 2 == 0)
            {
                d.children.push_back(
                    {static_cast<int64_t>(k), static_cast<int64_t>(k + 1), static_cast<int64_t>(k + 2)});
            }
            else
            {
                d.children.push_back(
                    {static_cast<int64_t>(k + 1), static_cast<int64_t>(k), static_cast<int64_t>(k + 2)});
            }
        }
        return d;
    }
    case VTK_ElementType::PENTAGONAL_PRISM: {
        if (n_in != 10)
        {
            throw std::runtime_error("VTK_PENTAGONAL_PRISM must have 10 nodes.");
        }
        // VTK order: base ring 0-4, then top ring 5-9 (same for each node).
        // Fan-triangulate the ring from node 0 -> 3 wedges.
        return {Wedge, {{0, 1, 2, 5, 6, 7}, {0, 2, 3, 5, 7, 8}, {0, 3, 4, 5, 8, 9}}};
    }
    case VTK_ElementType::HEXAGONAL_PRISM: {
        if (n_in != 12)
        {
            throw std::runtime_error("VTK_HEXAGONAL_PRISM must have 12 nodes.");
        }
        // VTK order: base ring 0-5, then top ring 6-11.
        // Fan-triangulate the ring from node 0 -> 4 wedges.
        return {Wedge, {{0, 1, 2, 6, 7, 8}, {0, 2, 3, 6, 8, 9}, {0, 3, 4, 6, 9, 10}, {0, 4, 5, 6, 10, 11}}};
    }
    case VTK_ElementType::POLYGON:
        // Needs the node coordinates: handled by decompose_polygon().
        throw std::logic_error("VTK_POLYGON must be decomposed with decompose_polygon().");
    default:
        throw std::runtime_error(std::format("Unsupported VTK cell type: {}", std::to_underlying(t)));
    }
}

std::string vtk_cell_type_name(uint8_t id)
{
    switch (id)
    {
    case 0:
        return "EMPTY_CELL";
    case 7:
        return "POLYGON";
    case 21:
        return "QUADRATIC_EDGE";
    case 22:
        return "QUADRATIC_TRIANGLE";
    case 23:
        return "QUADRATIC_QUAD";
    case 24:
        return "QUADRATIC_TETRA";
    case 25:
        return "QUADRATIC_HEXAHEDRON";
    case 26:
        return "QUADRATIC_WEDGE";
    case 27:
        return "QUADRATIC_PYRAMID";
    case 28:
        return "BIQUADRATIC_QUAD";
    case 29:
        return "TRIQUADRATIC_HEXAHEDRON";
    case 41:
        return "CONVEX_POINT_SET";
    case 42:
        return "POLYHEDRON";
    default:
        if (id >= 68 && id <= 75)
        {
            return std::format("LAGRANGE ({})", id);
        }
        if (id >= 76 && id <= 83)
        {
            return std::format("BEZIER ({})", id);
        }
        return std::format("type {}", id);
    }
}

} // namespace mesh_tools::io::vtu::detail

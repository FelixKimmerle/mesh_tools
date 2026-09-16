#pragma once

#include <cstdint>
#include <format>
#include <iostream>
#include <string>
#include <vector>

namespace mesh_tools
{

class ElementType
{
  public:
    uint8_t topology_bits;
    uint8_t dim;
    uint8_t order = 1;
    uint8_t num_linear_nodes;

    /* Element type describes a primitive element type
     * topology bits describe an action that is performed for each dimention above 0
     * 0: Cone:  Add one point and connect all existing points to it
     * 1: Prism: Extrude all points
     * The canonical form always does Cone first
     * It does not realy matter with what we begin since Cone and Prism simply add one point to a point giving us a line
     * (1 + 1 == 1 <=> 1 * 2 == 2)
     */
    constexpr ElementType(uint8_t bits, uint8_t dim, uint8_t order = 1)
        : topology_bits(dim == 0 ? 0 : (bits & 0xFE)), dim(dim), order(order), num_linear_nodes(0)
    {
        num_linear_nodes = get_linear_nodes(*this);
    }

    static constexpr uint8_t get_linear_nodes(const ElementType& sig)
    {
        uint8_t nodes = 1;

        for (uint8_t i = 0; i < sig.dim; ++i)
        {
            bool is_prism = (sig.topology_bits >> i) & 1;
            if (is_prism)
            {
                nodes = nodes * 2;
            }
            else
            {
                nodes = nodes + 1;
            }
        }
        return nodes;
    }

    // Helper to print exactly 'dim' bits (MSB to LSB for readable printing)
    std::string get_binary_string() const
    {
        if (dim == 0)
        {
            return "none";
        }

        std::string bits = "";
        for (int i = dim - 1; i >= 0; --i)
        {
            bits += ((topology_bits >> i) & 1) ? '1' : '0';
        }
        return bits;
    }

    std::string get_canonical_name() const
    {
        std::string name = "Point";
        for (uint8_t i = 0; i < dim; ++i)
        {
            bool is_prism = (topology_bits >> i) & 1;
            if (is_prism)
            {
                name = "Prism(" + name + ")";
            }
            else
            {
                name = "Cone(" + name + ")";
            }
        }
        return name;
    }

    // Classic stream overrider
    friend std::ostream& operator<<(std::ostream& os, const ElementType& el)
    {
        os << "[Dim: " << +el.dim << " | Bits: " << el.get_binary_string() << " | Nodes: " << +el.num_linear_nodes
           << " | Order: " << +el.order << "] "
           << "Formula: " << el.get_canonical_name();
        return os;
    }
};

namespace elements
{
// 0D
constexpr ElementType Point(0, 0);

// 1D
constexpr ElementType Line(0b0, 1);

// 2D
constexpr ElementType Triangle(0b00, 2);
constexpr ElementType Quad(0b10, 2);

// 3D
constexpr ElementType Tet(0b000, 3);
constexpr ElementType Pyramid(0b010, 3);
constexpr ElementType Wedge(0b100, 3);
constexpr ElementType Hex(0b110, 3);
} // namespace elements

template <typename T_INDEX> class CellBlock
{
  public:
    std::string name;
    ElementType element_type;
    std::vector<T_INDEX> connectivity;
};

template <typename T_INDEX, typename T_COORDS, typename T_DATA> class Mesh
{
  public:
    std::vector<CellBlock<T_INDEX>> cell_blocks;
    std::vector<T_COORDS> points;
};

} // namespace mesh_tools

template <> struct std::formatter<mesh_tools::ElementType>
{
    constexpr auto parse(std::format_parse_context& ctx)
    {
        return ctx.begin();
    }

    auto format(const mesh_tools::ElementType& el, std::format_context& ctx) const
    {
        return std::format_to(ctx.out(), "[Dim: {} | Bits: {:>4} | Nodes: {} | Order: {}] Formula: {}",
                              static_cast<int>(el.dim), // Cast prevents uint8_t printing as ASCII
                              el.get_binary_string(), static_cast<int>(el.num_linear_nodes), static_cast<int>(el.order),
                              el.get_canonical_name());
    }
};

template <typename T_INDEX, typename T_COORDS, typename T_DATA>
struct std::formatter<mesh_tools::Mesh<T_INDEX, T_COORDS, T_DATA>>
{
    constexpr auto parse(std::format_parse_context& ctx)
    {
        return ctx.begin();
    }

    auto format(const mesh_tools::Mesh<T_INDEX, T_COORDS, T_DATA>& mesh, std::format_context& ctx) const
    {
        // Mesh header and point count (assuming 3D flat coordinates: points.size() / 3)
        auto out = std::format_to(ctx.out(), "<mesh_tools::Mesh object>\n");
        out = std::format_to(out, "  Number of points: {}\n", mesh.points.size() / 3);

        // Calculate total cells across all blocks
        size_t total_cells = 0;
        for (const auto& block : mesh.cell_blocks)
        {
            if (block.element_type.num_linear_nodes > 0)
            {
                total_cells += block.connectivity.size() / block.element_type.num_linear_nodes;
            }
        }

        // Print cell breakdown, mirroring python's meshio style
        if (total_cells == 0)
        {
            out = std::format_to(out, "  Number of cells: 0\n");
        }
        else
        {
            out = std::format_to(out, "  Number of cells:\n");
            for (const auto& block : mesh.cell_blocks)
            {
                if (block.element_type.num_linear_nodes > 0)
                {
                    size_t num_cells = block.connectivity.size() / block.element_type.num_linear_nodes;

                    // Uses the canonical name (e.g. "Triangle", "Hexahedron")
                    out = std::format_to(out, "    {}: {}\n", block.element_type.get_canonical_name(), num_cells);
                }
            }
        }

        return out;
    }
};

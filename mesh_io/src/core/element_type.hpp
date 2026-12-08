#pragma once
#include <array>
#include <cstdint>
#include <format>
#include <ostream>
#include <span>
#include <string>
#include <string_view>

namespace mesh_tools
{

class ElementType
{
  public:
    uint8_t topology_bits;
    uint8_t dim;
    uint8_t order = 1;
    uint8_t num_linear_nodes;

    constexpr ElementType() : topology_bits(0), dim(0), order(1), num_linear_nodes(1)
    {
    }

    /* Element type describes a primitive element type
     * topology bits describe an action that is performed for each dimension transition above 1D
     * Bit 0: 1D -> 2D transformation
     * Bit 1: 2D -> 3D transformation
     *
     * 0: Cone (C): Add one point and connect all existing points to it
     * 1: Prism (P): Extrude all points
     *
     * The transition from 0D to 1D is redundant (always yields a 2-node line),
     * so it is not stored. The canonical name is built left-to-right (1D upwards).
     */
    constexpr ElementType(uint8_t bits, uint8_t dim, uint8_t order = 1)
        : topology_bits(bits), dim(dim), order(order), num_linear_nodes(0)
    {
        num_linear_nodes = get_linear_nodes(bits, dim);
    }

    static constexpr uint8_t get_linear_nodes(uint8_t bits, uint8_t d)
    {
        if (d == 0)
        {
            return 1;
        }

        uint8_t nodes = 2; // 1D base is always a Line (2 nodes)

        for (uint8_t i = 0; i < d - 1; ++i)
        {
            bool is_prism = (bits >> i) & 1;
            nodes = is_prism ? (nodes * 2) : (nodes + 1);
        }
        return nodes;
    }

    static constexpr uint8_t get_lsb_mask_u8(int n)
    {
        if (n <= 0)
        {
            return 0;
        }
        if (n >= 8)
        {
            return 0xFF; // All 8 bits set to 1
        }
        return static_cast<uint8_t>((1 << n) - 1);
    }

    ElementType next() const
    {
        if (dim == 0)
        {
            return ElementType(0, 1);
        }
        if (topology_bits >= get_lsb_mask_u8(dim - 1))
        {
            return ElementType(0, dim + 1);
        }
        return ElementType(topology_bits + 1, dim);
    }

    constexpr std::string get_friendly_name() const
    {
        if (dim == 0)
        {
            return "Point";
        }
        if (dim == 1)
        {
            return "Line";
        }
        if (dim == 2)
        {
            if (topology_bits == 0)
            {
                return "Triangle";
            }
            if (topology_bits == 1)
            {
                return "Quad";
            }
        }
        if (dim == 3)
        {
            if (topology_bits == 0)
            {
                return "Tetrahedron";
            }
            if (topology_bits == 1)
            {
                return "Pyramid";
            }
            if (topology_bits == 2)
            {
                return "Wedge";
            }
            if (topology_bits == 3)
            {
                return "Hexahedron";
            }
        }
        return "Unknown";
    }

    constexpr std::string get_canonical_name() const
    {
        if (dim == 0)
        {
            return "";
        }
        if (dim == 1)
        {
            return "P";
        }

        std::string name;
        for (uint8_t i = 0; i < dim - 1; ++i)
        {
            name += ((topology_bits >> i) & 1) ? 'P' : 'C';
        }
        return "P" + name;
    }

    friend std::ostream& operator<<(std::ostream& os, const ElementType& el)
    {
        os << el.get_friendly_name() << ": dim: " << +el.dim << " num nodes: " << +el.num_linear_nodes << " ("
           << el.get_canonical_name() << ")";
        return os;
    }

    constexpr bool operator==(const ElementType& other) const noexcept
    {
        return (this->dim == other.dim) && (this->topology_bits == other.topology_bits) && (this->order == other.order);
    }
};

namespace elements
{
// 0D
constexpr ElementType Point(0, 0);

// 1D
constexpr ElementType Line(0, 1);

// 2D
constexpr ElementType Triangle(0b0, 2); // 1D -> Cone
constexpr ElementType Quad(0b1, 2);     // 1D -> Prism

// 3D
constexpr ElementType Tet(0b00, 3);     // Triangle -> Cone
constexpr ElementType Pyramid(0b01, 3); // Quad -> Cone
constexpr ElementType Wedge(0b10, 3);   // Triangle -> Prism
constexpr ElementType Hex(0b11, 3);     // Quad -> Prism

} // namespace elements

// True if mesh_io's internal ("prism") node order differs from standard VTK /
// cyclic node order (also used by meshio and Exodus II for linear elements).
[[nodiscard]] constexpr bool needs_vtk_reorder(ElementType el) noexcept
{
    return el == elements::Quad || el == elements::Pyramid || el == elements::Hex;
}

// Node permutation between mesh_io's internal ("prism") node order and VTK /
// cyclic node order:
//   vtk_node[k]      = internal_node[perm[k]]
//   internal_node[k] = vtk_node[perm[k]]
// All permutations are involutions (self-inverse). Returns an empty span only
// for unsupported / higher-order element types.
[[nodiscard]] constexpr std::span<const int> to_vtk_order(ElementType el) noexcept
{
    static constexpr std::array<int, 1> point = {0};
    static constexpr std::array<int, 2> line = {0, 1};
    static constexpr std::array<int, 3> tri = {0, 1, 2};
    static constexpr std::array<int, 4> quad = {0, 1, 3, 2};
    static constexpr std::array<int, 4> tet = {0, 1, 2, 3};
    static constexpr std::array<int, 5> pyramid = {0, 1, 3, 2, 4};
    static constexpr std::array<int, 6> wedge = {0, 1, 2, 3, 4, 5};
    static constexpr std::array<int, 8> hex = {0, 1, 3, 2, 4, 5, 7, 6};

    if (el == elements::Point)
    {
        return point;
    }
    if (el == elements::Line)
    {
        return line;
    }
    if (el == elements::Triangle)
    {
        return tri;
    }
    if (el == elements::Quad)
    {
        return quad;
    }
    if (el == elements::Tet)
    {
        return tet;
    }
    if (el == elements::Pyramid)
    {
        return pyramid;
    }
    if (el == elements::Wedge)
    {
        return wedge;
    }
    if (el == elements::Hex)
    {
        return hex;
    }
    return {};
}

// Inverse of to_vtk_order() (identical since every linear permutation is an involution).
[[nodiscard]] constexpr std::span<const int> from_vtk_order(ElementType el) noexcept
{
    return to_vtk_order(el);
}

} // namespace mesh_tools

template <> struct std::formatter<mesh_tools::ElementType>
{
    constexpr auto parse(std::format_parse_context& ctx)
    {
        return ctx.begin();
    }

    auto format(const mesh_tools::ElementType& el, std::format_context& ctx) const
    {
        return std::format_to(ctx.out(), "{}: dim: {} num nodes: {} ({})", el.get_friendly_name(),
                              static_cast<int>(el.dim), static_cast<int>(el.num_linear_nodes), el.get_canonical_name());
    }
};

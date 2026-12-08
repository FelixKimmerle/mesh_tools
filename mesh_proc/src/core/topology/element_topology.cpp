#include "element_topology.hpp"

namespace mesh_tools::proc
{

namespace
{

using F = LocalFace;
using E = LocalEdge;

// Node coordinates of the reference elements (see generate_primitive_mesh):
//   Triangle: 0(0,0) 1(1,0) 2(0,1)
//   Quad:     0(0,0) 1(1,0) 2(0,1) 3(1,1)
//   Tet:      triangle + 3(0,0,1)
//   Pyramid:  quad     + 4(0,0,1)
//   Wedge:    triangle + 3..5 = 0..2 shifted by +z
//   Hex:      quad     + 4..7 = 0..3 shifted by +z

constexpr F triangle_faces[] = {{3, {0, 1, 2}}};
constexpr F quad_faces[] = {{4, {0, 1, 3, 2}}};

constexpr F tet_faces[] = {
    {3, {0, 2, 1}}, // z = 0
    {3, {0, 1, 3}}, // y = 0
    {3, {0, 3, 2}}, // x = 0
    {3, {1, 2, 3}}, // slanted
};

constexpr F pyramid_faces[] = {
    {4, {0, 2, 3, 1}}, // base z = 0
    {3, {0, 1, 4}},    // y = 0
    {3, {1, 3, 4}},    // x = 1
    {3, {3, 2, 4}},    // y = 1
    {3, {2, 0, 4}},    // x = 0
};

constexpr F wedge_faces[] = {
    {3, {0, 2, 1}},    // bottom
    {3, {3, 4, 5}},    // top
    {4, {0, 1, 4, 3}}, // y = 0
    {4, {1, 2, 5, 4}}, // slanted
    {4, {2, 0, 3, 5}}, // x = 0
};

constexpr F hex_faces[] = {
    {4, {0, 2, 3, 1}}, // z = 0
    {4, {4, 5, 7, 6}}, // z = 1
    {4, {0, 1, 5, 4}}, // y = 0
    {4, {1, 3, 7, 5}}, // x = 1
    {4, {3, 2, 6, 7}}, // y = 1
    {4, {2, 0, 4, 6}}, // x = 0
};

constexpr E line_edges[] = {{0, 1}};
constexpr E triangle_edges[] = {{0, 1}, {1, 2}, {2, 0}};
constexpr E quad_edges[] = {{0, 1}, {1, 3}, {3, 2}, {2, 0}};
constexpr E tet_edges[] = {{0, 1}, {1, 2}, {2, 0}, {0, 3}, {1, 3}, {2, 3}};
constexpr E pyramid_edges[] = {{0, 1}, {1, 3}, {3, 2}, {2, 0}, {0, 4}, {1, 4}, {2, 4}, {3, 4}};
constexpr E wedge_edges[] = {{0, 1}, {1, 2}, {2, 0}, {3, 4}, {4, 5}, {5, 3}, {0, 3}, {1, 4}, {2, 5}};
constexpr E hex_edges[] = {{0, 1}, {1, 3}, {3, 2}, {2, 0}, {4, 5}, {5, 7},
                           {7, 6}, {6, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};

} // namespace

bool is_supported(const ElementType& type)
{
    return type.order == 1 && type.dim <= 3;
}

size_t nodes_per_cell(const ElementType& type)
{
    return type.num_linear_nodes;
}

std::span<const LocalFace> element_faces(const ElementType& type)
{
    if (!is_supported(type))
    {
        return {};
    }

    using namespace elements;
    if (type == Triangle)
    {
        return triangle_faces;
    }
    if (type == Quad)
    {
        return quad_faces;
    }
    if (type == Tet)
    {
        return tet_faces;
    }
    if (type == Pyramid)
    {
        return pyramid_faces;
    }
    if (type == Wedge)
    {
        return wedge_faces;
    }
    if (type == Hex)
    {
        return hex_faces;
    }
    return {};
}

std::span<const LocalEdge> element_edges(const ElementType& type)
{
    if (!is_supported(type))
    {
        return {};
    }

    using namespace elements;
    if (type == Line)
    {
        return line_edges;
    }
    if (type == Triangle)
    {
        return triangle_edges;
    }
    if (type == Quad)
    {
        return quad_edges;
    }
    if (type == Tet)
    {
        return tet_edges;
    }
    if (type == Pyramid)
    {
        return pyramid_edges;
    }
    if (type == Wedge)
    {
        return wedge_edges;
    }
    if (type == Hex)
    {
        return hex_edges;
    }
    return {};
}

} // namespace mesh_tools::proc

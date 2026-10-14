#pragma once

#include "element_type.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace mesh_tools::proc
{

// Largest face of any supported linear element (a quad).
inline constexpr size_t max_face_nodes = 4;

// A face of an element in element-local node indices.
// The nodes form a closed polygon loop. For 3D elements the loop is ordered
// counter-clockwise when viewed from outside the element (outward normal).
struct LocalFace
{
    uint8_t num_nodes = 0;
    std::array<uint8_t, max_face_nodes> nodes{};
};

// An edge of an element in element-local node indices.
struct LocalEdge
{
    std::array<uint8_t, 2> nodes{};
};

// True for the linear elements whose topology is tabulated here:
// Point, Line, Triangle, Quad, Tet, Pyramid, Wedge, Hex.
bool is_supported(const ElementType& type);

// Number of nodes that make up one cell in the connectivity array.
// Only linear (order 1) elements are supported for now.
size_t nodes_per_cell(const ElementType& type);

// Faces of an element:
//   3D -> its boundary faces
//   2D -> the element itself (one face)
//   0D / 1D / unsupported -> empty
//
// Node numbering follows the internal mesh_io order defined by
// generate_primitive_mesh() ("prism order", x fastest), e.g. quad nodes are
// (0,0) (1,0) (0,1) (1,1), so the quad loop is 0-1-3-2.
std::span<const LocalFace> element_faces(const ElementType& type);

// Edges of an element:
//   1D -> the line itself, 2D / 3D -> all element edges
//   0D / unsupported -> empty
std::span<const LocalEdge> element_edges(const ElementType& type);

} // namespace mesh_tools::proc

#pragma once

#include "element_type.hpp"

#include <array>
#include <cstdint>
#include <span>
#include <vector>

// Boundaries of elements, derived from how an ElementType is built (no hand
// written tables): every element is a line extruded dimension by dimension,
// either as a *cone* (one apex node joined to all nodes) or as a *prism* (all
// nodes copied and shifted). The boundary follows from that construction:
//
//   boundary(Line)      = { Point 0, Point 1 }
//   boundary(Cone(X))   = { X }                    (the base, nodes 0..n-1)
//                       + { Cone(F) : F in boundary(X) }   (F's nodes + the apex n)
//   boundary(Prism(X))  = { X, X shifted }         (bottom 0..n-1, top n..2n-1)
//                       + { Prism(F) : F in boundary(X) }  (F's nodes + the same nodes + n)
//
// Sub-element nodes are in the sub-element's own construction ("prism") order,
// the order mesh_io stores cells in, so a sub-element is a valid element of its
// type (e.g. a hex's quad faces are quads in mesh_io node order).
namespace mesh_tools::proc
{

// Most nodes of a supported linear element (a hexahedron).
inline constexpr size_t max_element_nodes = 8;

// A sub-element of an element: its type and its nodes as element-local indices.
struct SubElement
{
    ElementType type;
    uint8_t num_nodes = 0;
    std::array<uint8_t, max_element_nodes> nodes{};

    std::span<const uint8_t> local_nodes() const
    {
        return {nodes.data(), num_nodes};
    }
};

// ---- Low level: one element type --------------------------------------------

// The codimension-1 boundary ("facets") of an element type, from its construction:
// a tet's 4 triangles, a wedge's 2 triangles + 3 quads, a quad's 4 lines, a line's
// 2 points. Empty for points. Cached per type.
std::span<const SubElement> facets(const ElementType& type);

// All distinct sub-elements of dimension `dim` (< type.dim), e.g. the 12 edges or
// 8 vertices of a hex. dim == type.dim gives the element itself. Cached per type.
std::span<const SubElement> sub_elements(const ElementType& type, uint8_t dim);

// Nodes of a 2D sub-element (or element) as a closed polygon loop: triangles are
// already loops, a quad's prism order 0 1 2 3 is the loop 0 1 3 2.
std::vector<uint8_t> polygon_loop(const SubElement& face);

// The type that results from a cone / prism over `base` (Cone(Point) and
// Prism(Point) are both a Line).
ElementType cone_of(const ElementType& base);
ElementType prism_of(const ElementType& base);

// ---- Faces and edges of an element, numbered like MeshTopology --------------
//
// Fixed per element type, so code that walks the cells of a mesh without
// storing their faces (a ray tracer, a GPU vertex shader, an on-demand face
// iterator) can enumerate them by (cell, local index) and still agree with the
// unique ids: local face k of element e is MeshTopology::element_faces(e)[k],
// local edge k is MeshTopology::element_edges(e)[k].

// Largest polygon of a linear element's boundary (a quad).
inline constexpr size_t max_loop_nodes = 4;

// A face as a closed polygon loop of element-local nodes (polygon_loop() order).
// The orientation is not normalized: where it matters (outward normals) compare
// with the cell center, which also handles inverted elements.
struct FaceLoop
{
    uint8_t num_nodes = 0;
    std::array<uint8_t, max_loop_nodes> nodes{};

    std::span<const uint8_t> local_nodes() const
    {
        return {nodes.data(), num_nodes};
    }
};

// The 2D faces of an element: 3D -> its facets in facets() order, 2D -> the
// element itself (one loop), 0D / 1D -> none. Cached per type.
std::span<const FaceLoop> face_loops(const ElementType& type);

// The edges of an element as node pairs, in sub_elements(type, 1) order (a line:
// the line itself, a point: none). Cached per type.
std::span<const std::array<uint8_t, 2>> edge_node_pairs(const ElementType& type);

} // namespace mesh_tools::proc

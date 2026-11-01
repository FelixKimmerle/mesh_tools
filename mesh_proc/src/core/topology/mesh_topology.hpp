#pragma once

#include "core/mesh_types.hpp"
#include "core/progress.hpp"
#include "element_boundary.hpp"

#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <vector>

// Unambiguous ids and adjacency of all topological entities of a mesh:
//
//   nodes     the points (node id = point index)
//   edges     unique 1D entities: 1D elements of the file, and edges induced by
//             the boundaries of 2D / 3D elements
//   faces     unique 2D entities: 2D elements of the file ("area elements"), and
//             faces induced by the boundaries of 3D elements
//   elements  the cells of the file, in every dimension (global id over all
//             cell blocks: block 0 first, then block 1, ...)
//
// An edge / face is *original* when it is an element of the file (its element id
// is known) and *induced* otherwise. A face shared by two volume elements, or a
// 2D element lying on a volume element's boundary, is one face (one id).
// Sub-entities are derived from the ElementType construction (element_boundary.hpp).
namespace mesh_tools::proc
{

inline constexpr uint32_t no_id = std::numeric_limits<uint32_t>::max();

enum class EntityKind : uint8_t
{
    Node,
    Edge,
    Face,
    Element,
};

class MeshTopology
{
  public:
    // ---- Elements (cells of the file) ----
    size_t num_elements() const
    {
        return m_element_type.size();
    }
    uint32_t element_id(CellRef cell) const
    {
        return static_cast<uint32_t>(m_block_first[cell.block] + cell.cell);
    }
    CellRef element_cell(uint32_t element) const;
    ElementType element_type(uint32_t element) const
    {
        return m_types[m_element_type[element]];
    }
    // Faces of an element: 3D: one per facet, in facets(type) order; 2D: the element itself.
    std::span<const uint32_t> element_faces(uint32_t element) const
    {
        return csr(m_element_faces_offsets, m_element_faces, element);
    }
    // Edges of an element: 2D / 3D: in sub_elements(type, 1) order; 1D: the element itself.
    std::span<const uint32_t> element_edges(uint32_t element) const
    {
        return csr(m_element_edges_offsets, m_element_edges, element);
    }

    // ---- Faces ----
    size_t num_faces() const
    {
        return m_face_element.size();
    }
    ElementType face_type(uint32_t face) const
    {
        return m_face_nodes[face][3] == no_id ? elements::Triangle : elements::Quad;
    }
    // Nodes in mesh_io (prism) order of the face type.
    std::span<const uint32_t> face_nodes(uint32_t face) const
    {
        return {m_face_nodes[face].data(), m_face_nodes[face][3] == no_id ? size_t(3) : size_t(4)};
    }
    // The 2D element of the file this face is, or no_id for an induced face.
    uint32_t face_element(uint32_t face) const
    {
        return m_face_element[face];
    }
    bool face_is_original(uint32_t face) const
    {
        return m_face_element[face] != no_id;
    }
    // Volume elements having this face on their boundary (1: outer surface, 2: interior).
    std::span<const uint32_t> face_volumes(uint32_t face) const
    {
        return csr(m_face_volumes_offsets, m_face_volumes, face);
    }
    std::span<const uint32_t> face_edges(uint32_t face) const
    {
        return csr(m_face_edges_offsets, m_face_edges, face);
    }

    // ---- Edges ----
    size_t num_edges() const
    {
        return m_edge_element.size();
    }
    std::array<uint32_t, 2> edge_nodes(uint32_t edge) const
    {
        return m_edge_nodes[edge];
    }
    // The 1D element of the file this edge is, or no_id for an induced edge.
    uint32_t edge_element(uint32_t edge) const
    {
        return m_edge_element[edge];
    }
    bool edge_is_original(uint32_t edge) const
    {
        return m_edge_element[edge] != no_id;
    }

    // ---- Nodes ----
    size_t num_nodes() const
    {
        return m_node_element.size();
    }
    // The 0D element (vertex cell) of the file at this node, or no_id.
    uint32_t node_element(uint32_t node) const
    {
        return m_node_element[node];
    }

    // ---- Lookup ----
    // The face of `element` with exactly these nodes (any order), if any.
    std::optional<uint32_t> find_face(uint32_t element, std::span<const int64_t> nodes) const;
    // The edge of `element` between two nodes, if any.
    std::optional<uint32_t> find_edge(uint32_t element, int64_t a, int64_t b) const;

  private:
    friend MeshTopology build_topology(const Mesh64& mesh, const ProgressFn& progress);

    template <typename T>
    static std::span<const T> csr(const std::vector<uint64_t>& offsets, const std::vector<T>& values, uint32_t i)
    {
        return {values.data() + offsets[i], values.data() + offsets[i + 1]};
    }

    std::vector<uint64_t> m_block_first; // first element id per cell block (+ total at the end)
    std::vector<ElementType> m_types;    // distinct element types
    std::vector<uint8_t> m_element_type; // index into m_types per element
    std::vector<uint64_t> m_element_faces_offsets;
    std::vector<uint32_t> m_element_faces;
    std::vector<uint64_t> m_element_edges_offsets;
    std::vector<uint32_t> m_element_edges;

    std::vector<std::array<uint32_t, 4>> m_face_nodes; // [3] == no_id for triangles
    std::vector<uint32_t> m_face_element;
    std::vector<uint64_t> m_face_volumes_offsets;
    std::vector<uint32_t> m_face_volumes;
    std::vector<uint64_t> m_face_edges_offsets;
    std::vector<uint32_t> m_face_edges;

    std::vector<std::array<uint32_t, 2>> m_edge_nodes;
    std::vector<uint32_t> m_edge_element;

    std::vector<uint32_t> m_node_element;
};

// Builds the topology of a mesh (parallel, O(n)). Unsupported (e.g. higher-order)
// blocks get element ids but no faces / edges. Ids are deterministic: faces and
// edges are numbered in the order of the first element (lowest element id, then
// local index) that has them.
MeshTopology build_topology(const Mesh64& mesh, const ProgressFn& progress = {});

} // namespace mesh_tools::proc

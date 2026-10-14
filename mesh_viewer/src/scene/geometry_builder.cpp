#include "geometry_builder.hpp"

#include "core/cell_geometry.hpp"
#include "core/triangulation.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace mesh_tools::viewer
{

std::array<float, 3> block_color(size_t block_index)
{
    // Muted palette that reads well on the dark background with black edges.
    static constexpr std::array<std::array<float, 3>, 8> palette = {{
        {0.70f, 0.72f, 0.75f}, // light gray
        {0.36f, 0.62f, 0.85f}, // blue
        {0.90f, 0.62f, 0.30f}, // orange
        {0.45f, 0.75f, 0.45f}, // green
        {0.82f, 0.45f, 0.50f}, // red
        {0.65f, 0.55f, 0.82f}, // purple
        {0.85f, 0.80f, 0.45f}, // yellow
        {0.45f, 0.78f, 0.78f}, // teal
    }};
    return palette[block_index % palette.size()];
}

MeshGeometry build_geometry(const proc::Mesh64& mesh, proc::TopologyMode mode, const Eigen::Vector3d& origin)
{
    using namespace proc;

    VisibleTopology topo = extract_visible_topology(mesh, mode);
    const auto centers = compute_cell_centers(mesh);

    // Group everything by cell block so each block is one contiguous draw range.
    // Faces are additionally ordered by cell so a cell's faces are contiguous (picking / highlight).
    auto by_block = [](const auto& a, const auto& b) { return a.cell.block < b.cell.block; };
    auto by_cell = [](const auto& a, const auto& b) {
        return a.cell.block != b.cell.block ? a.cell.block < b.cell.block : a.cell.cell < b.cell.cell;
    };
    std::stable_sort(topo.faces.begin(), topo.faces.end(), by_cell);
    std::stable_sort(topo.edges.begin(), topo.edges.end(), by_block);
    std::stable_sort(topo.nodes.begin(), topo.nodes.end(), by_block);

    auto to_float = [&](const Eigen::Vector3d& p) {
        const Eigen::Vector3d r = p - origin;
        return std::array<float, 3>{float(r.x()), float(r.y()), float(r.z())};
    };
    auto center_of = [&](CellRef c) { return centers[c.block][c.cell]; };

    MeshGeometry g;
    g.blocks.resize(mesh.cell_blocks.size());

    // --- Faces ---
    size_t vertex_estimate = 0;
    for (const auto& f : topo.faces)
        vertex_estimate += f.num_nodes;
    if (vertex_estimate > std::numeric_limits<uint32_t>::max())
        throw std::runtime_error("Mesh too large for 32-bit indices.");
    g.surface_vertices.reserve(vertex_estimate);
    g.surface_indices.reserve(topo.faces.size() * 6);
    g.surface_vertex_face.reserve(vertex_estimate);
    g.surface_vertex_node.reserve(vertex_estimate);
    if (num_points(mesh) > std::numeric_limits<uint32_t>::max())
        throw std::runtime_error("Mesh too large for 32-bit node ids.");
    g.face_cells.reserve(topo.faces.size());
    g.face_first_index.reserve(topo.faces.size());

    for (Face face : topo.faces)
    {
        const bool volume_face = mesh.cell_blocks[face.cell.block].element_type.dim == 3;
        const Eigen::Vector3d cell_center = center_of(face.cell);
        Eigen::Vector3d normal = polygon_normal(mesh, face.loop());

        // Face tables are outward for well-formed elements; enforce it geometrically
        // so inverted elements or other node-order conventions still shade correctly.
        if (volume_face && normal.dot(polygon_center(mesh, face.loop()) - cell_center) < 0.0)
        {
            std::reverse(face.nodes.begin(), face.nodes.begin() + face.num_nodes);
            normal = -normal;
        }

        const auto base = static_cast<uint32_t>(g.surface_vertices.size());
        const auto face_index = static_cast<uint32_t>(g.face_cells.size());
        g.face_cells.push_back(face.cell);
        g.face_first_index.push_back(static_cast<uint32_t>(g.surface_indices.size()));
        const auto color = block_color(face.cell.block);
        const auto n = std::array<float, 3>{float(normal.x()), float(normal.y()), float(normal.z())};
        const auto c = to_float(cell_center);
        for (int64_t node : face.loop())
        {
            g.surface_vertices.push_back({to_float(point(mesh, node)), n, c, color});
            g.surface_vertex_face.push_back(face_index);
            g.surface_vertex_node.push_back(static_cast<uint32_t>(node));
        }

        BlockRange& range = g.blocks[face.cell.block];
        if (range.index_count == 0)
            range.first_index = static_cast<uint32_t>(g.surface_indices.size());
        const LocalTriangulation tris = triangulate_face(mesh, face);
        for (uint8_t t = 0; t < tris.count; ++t)
            for (uint8_t k : tris.triangles[t])
                g.surface_indices.push_back(base + k);
        range.index_count = static_cast<uint32_t>(g.surface_indices.size()) - range.first_index;
    }

    // --- Edges ---
    g.edge_vertices.reserve(topo.edges.size() * 2);
    for (const auto& e : topo.edges)
    {
        BlockRange& range = g.blocks[e.cell.block];
        if (range.edge_vertex_count == 0)
            range.first_edge_vertex = static_cast<uint32_t>(g.edge_vertices.size());
        range.edge_vertex_count += 2;
        const auto c = to_float(center_of(e.cell));
        g.edge_vertices.push_back({to_float(point(mesh, e.nodes[0])), c});
        g.edge_vertices.push_back({to_float(point(mesh, e.nodes[1])), c});
    }

    // --- Nodes ---
    g.node_vertices.reserve(topo.nodes.size());
    for (const auto& n : topo.nodes)
    {
        BlockRange& range = g.blocks[n.cell.block];
        if (range.node_count == 0)
            range.first_node = static_cast<uint32_t>(g.node_vertices.size());
        ++range.node_count;
        g.node_vertices.push_back({to_float(point(mesh, n.node)), to_float(center_of(n.cell))});
    }

    return g;
}

} // namespace mesh_tools::viewer

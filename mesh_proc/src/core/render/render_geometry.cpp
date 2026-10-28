#include "render_geometry.hpp"

#include "core/cell_geometry.hpp"
#include "core/triangulation.hpp"
#include "parallel/parallel.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace mesh_tools::proc
{

namespace
{

template <typename T> void sort_by_block(std::vector<T>& items)
{
    auto by_block = [](const T& a, const T& b) { return a.cell.block < b.cell.block; };
    if (!std::is_sorted(items.begin(), items.end(), by_block))
        std::stable_sort(items.begin(), items.end(), by_block);
}

} // namespace

RenderGeometry build_render_geometry(const Mesh64& mesh, TopologyMode mode, const Eigen::Vector3d& origin,
                                     const ProgressFn& progress)
{
    report(progress, "Extracting topology", 0.0f);
    VisibleTopology topo = extract_visible_topology(mesh, mode);
    report(progress, "Cell centers", 0.45f);
    const auto centers = compute_cell_centers(mesh);

    // Faces must be grouped by cell (picking / highlighting) and edges / nodes by
    // block (per-block draw ranges). The extraction already returns faces in cell
    // order; edges / nodes may need a (stable) sort.
    auto by_cell = [](const Face& a, const Face& b) {
        return a.cell.block != b.cell.block ? a.cell.block < b.cell.block : a.cell.cell < b.cell.cell;
    };
    if (!std::is_sorted(topo.faces.begin(), topo.faces.end(), by_cell))
        std::stable_sort(topo.faces.begin(), topo.faces.end(), by_cell);
    sort_by_block(topo.edges);
    sort_by_block(topo.nodes);

    if (num_points(mesh) > std::numeric_limits<uint32_t>::max())
        throw std::runtime_error("Mesh too large for 32-bit node ids.");

    auto to_float = [&](const Eigen::Vector3d& p) {
        const Eigen::Vector3d r = p - origin;
        return std::array<float, 3>{float(r.x()), float(r.y()), float(r.z())};
    };
    auto center_of = [&](CellRef c) { return centers[c.block][c.cell]; };

    RenderGeometry g;
    g.blocks.resize(mesh.cell_blocks.size());

    // --- Faces: offsets first (prefix sums), then every face independently ---
    report(progress, "Triangulating", 0.55f);
    const size_t num_faces = topo.faces.size();
    std::vector<uint64_t> vertex_offset(num_faces + 1, 0), index_offset(num_faces + 1, 0);
    for (size_t f = 0; f < num_faces; ++f)
    {
        const uint8_t n = topo.faces[f].num_nodes;
        vertex_offset[f + 1] = vertex_offset[f] + n;
        index_offset[f + 1] = index_offset[f] + 3 * size_t(n >= 3 ? n - 2 : 0);
    }
    if (vertex_offset.back() > std::numeric_limits<uint32_t>::max() ||
        index_offset.back() > std::numeric_limits<uint32_t>::max())
        throw std::runtime_error("Mesh too large for 32-bit indices.");

    g.surface_vertices.resize(vertex_offset.back());
    g.surface_vertex_face.resize(vertex_offset.back());
    g.surface_vertex_node.resize(vertex_offset.back());
    g.surface_indices.resize(index_offset.back());
    g.face_cells.resize(num_faces);
    g.face_first_index.resize(num_faces);

    parallel::for_each_index(
        num_faces,
        [&](size_t f) {
            Face face = topo.faces[f];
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

            const auto base = static_cast<uint32_t>(vertex_offset[f]);
            g.face_cells[f] = face.cell;
            g.face_first_index[f] = static_cast<uint32_t>(index_offset[f]);
            const auto n = std::array<float, 3>{float(normal.x()), float(normal.y()), float(normal.z())};
            const auto c = to_float(cell_center);
            for (uint8_t k = 0; k < face.num_nodes; ++k)
            {
                const int64_t node = face.nodes[k];
                g.surface_vertices[base + k] = {to_float(point(mesh, node)), n, c, face.cell.block};
                g.surface_vertex_face[base + k] = static_cast<uint32_t>(f);
                g.surface_vertex_node[base + k] = static_cast<uint32_t>(node);
            }
            const LocalTriangulation tris = triangulate_face(mesh, face);
            uint32_t* out = g.surface_indices.data() + index_offset[f];
            for (uint8_t t = 0; t < tris.count; ++t)
                for (uint8_t k : tris.triangles[t])
                    *out++ = base + k;
        },
        1024);

    // Block ranges: faces are grouped by block.
    for (size_t f = 0; f < num_faces;)
    {
        const uint32_t b = g.face_cells[f].block;
        size_t e = f;
        while (e < num_faces && g.face_cells[e].block == b)
            ++e;
        g.blocks[b].first_index = static_cast<uint32_t>(index_offset[f]);
        g.blocks[b].index_count = static_cast<uint32_t>(index_offset[e] - index_offset[f]);
        f = e;
    }

    // --- Edges ---
    report(progress, "Edges and nodes", 0.85f);
    g.edge_vertices.resize(topo.edges.size() * 2);
    parallel::for_each_index(topo.edges.size(), [&](size_t i) {
        const Edge& e = topo.edges[i];
        const auto c = to_float(center_of(e.cell));
        g.edge_vertices[2 * i] = {to_float(point(mesh, e.nodes[0])), c};
        g.edge_vertices[2 * i + 1] = {to_float(point(mesh, e.nodes[1])), c};
    });
    for (size_t i = 0; i < topo.edges.size();)
    {
        const uint32_t b = topo.edges[i].cell.block;
        size_t e = i;
        while (e < topo.edges.size() && topo.edges[e].cell.block == b)
            ++e;
        g.blocks[b].first_edge_vertex = static_cast<uint32_t>(2 * i);
        g.blocks[b].edge_vertex_count = static_cast<uint32_t>(2 * (e - i));
        i = e;
    }

    // --- Nodes ---
    g.node_vertices.resize(topo.nodes.size());
    parallel::for_each_index(topo.nodes.size(), [&](size_t i) {
        const Node& n = topo.nodes[i];
        g.node_vertices[i] = {to_float(point(mesh, n.node)), to_float(center_of(n.cell))};
    });
    for (size_t i = 0; i < topo.nodes.size();)
    {
        const uint32_t b = topo.nodes[i].cell.block;
        size_t e = i;
        while (e < topo.nodes.size() && topo.nodes[e].cell.block == b)
            ++e;
        g.blocks[b].first_node = static_cast<uint32_t>(i);
        g.blocks[b].node_count = static_cast<uint32_t>(e - i);
        i = e;
    }

    // --- Mean edge length (typical element size) ---
    double edge_sum = 0.0;
    for (size_t i = 0; i + 1 < g.edge_vertices.size(); i += 2)
    {
        const auto& a = g.edge_vertices[i].position;
        const auto& b = g.edge_vertices[i + 1].position;
        edge_sum += std::hypot(double(a[0] - b[0]), double(a[1] - b[1]), double(a[2] - b[2]));
    }
    if (g.edge_vertices.size() >= 2)
        g.mean_edge_length = static_cast<float>(edge_sum / double(g.edge_vertices.size() / 2));

    report(progress, "Done", 1.0f);
    return g;
}

std::vector<spatial::Aabb> triangle_boxes(const RenderGeometry& g)
{
    auto vec = [](const std::array<float, 3>& a) { return Eigen::Vector3f(a[0], a[1], a[2]); };
    const size_t triangles = g.surface_indices.size() / 3;
    std::vector<spatial::Aabb> boxes(triangles);
    parallel::for_each_index(triangles, [&](size_t t) {
        for (int k = 0; k < 3; ++k)
            boxes[t].extend(vec(g.surface_vertices[g.surface_indices[3 * t + k]].position));
        boxes[t].extend(vec(g.surface_vertices[g.surface_indices[3 * t]].center)); // shrink target
    });
    return boxes;
}

std::shared_ptr<const SurfaceBvh> build_surface_bvh(const RenderGeometry& g)
{
    auto result = std::make_shared<SurfaceBvh>();
    // Groups: runs of faces of the same cell (faces are sorted by cell).
    std::vector<uint32_t> group_first_face;
    for (size_t f = 0; f < g.face_cells.size(); ++f)
        if (f == 0 || !(g.face_cells[f] == g.face_cells[f - 1]))
            group_first_face.push_back(static_cast<uint32_t>(f));
    const size_t groups = group_first_face.size();
    result->group_first_triangle.resize(groups + 1);
    for (size_t k = 0; k < groups; ++k)
        result->group_first_triangle[k] = g.face_first_index[group_first_face[k]] / 3;
    result->group_first_triangle[groups] = static_cast<uint32_t>(g.surface_indices.size() / 3);

    auto vec = [](const std::array<float, 3>& a) { return Eigen::Vector3f(a[0], a[1], a[2]); };
    std::vector<spatial::Aabb> boxes(groups);
    parallel::for_each_index(groups, [&](size_t k) {
        for (uint32_t t = result->group_first_triangle[k]; t < result->group_first_triangle[k + 1]; ++t)
            for (int v = 0; v < 3; ++v)
                boxes[k].extend(vec(g.surface_vertices[g.surface_indices[3 * t + v]].position));
        if (result->group_first_triangle[k] < result->group_first_triangle[k + 1]) // shrink target
            boxes[k].extend(vec(g.surface_vertices[g.surface_indices[3 * result->group_first_triangle[k]]].center));
    });
    result->bvh = spatial::Bvh(boxes);
    return result;
}

} // namespace mesh_tools::proc

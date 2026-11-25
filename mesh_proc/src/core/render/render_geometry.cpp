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

// Calls fn(block, first, end) for every run [first, end) of items 0 .. count-1 that
// belong to the same block (items are grouped by block).
template <typename BlockOf, typename Fn> void for_each_block_run(size_t count, BlockOf&& block_of, Fn&& fn)
{
    for (size_t first = 0; first < count;)
    {
        const uint32_t block = block_of(first);
        size_t end = first;
        while (end < count && block_of(end) == block)
            ++end;
        fn(block, first, end);
        first = end;
    }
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
    for_each_block_run(
        num_faces, [&](size_t f) { return g.face_cells[f].block; },
        [&](uint32_t b, size_t first, size_t end) {
            g.blocks[b].first_index = static_cast<uint32_t>(index_offset[first]);
            g.blocks[b].index_count = static_cast<uint32_t>(index_offset[end] - index_offset[first]);
        });

    // --- Edges ---
    report(progress, "Edges and nodes", 0.85f);
    g.edge_vertices.resize(topo.edges.size() * 2);
    parallel::for_each_index(topo.edges.size(), [&](size_t i) {
        const Edge& e = topo.edges[i];
        const auto c = to_float(center_of(e.cell));
        g.edge_vertices[2 * i] = {to_float(point(mesh, e.nodes[0])), c};
        g.edge_vertices[2 * i + 1] = {to_float(point(mesh, e.nodes[1])), c};
    });
    for_each_block_run(
        topo.edges.size(), [&](size_t i) { return topo.edges[i].cell.block; },
        [&](uint32_t b, size_t first, size_t end) {
            g.blocks[b].first_edge_vertex = static_cast<uint32_t>(2 * first);
            g.blocks[b].edge_vertex_count = static_cast<uint32_t>(2 * (end - first));
        });

    // --- Nodes ---
    g.node_vertices.resize(topo.nodes.size());
    parallel::for_each_index(topo.nodes.size(), [&](size_t i) {
        const Node& n = topo.nodes[i];
        g.node_vertices[i] = {to_float(point(mesh, n.node)), to_float(center_of(n.cell))};
    });
    for_each_block_run(
        topo.nodes.size(), [&](size_t i) { return topo.nodes[i].cell.block; },
        [&](uint32_t b, size_t first, size_t end) {
            g.blocks[b].first_node = static_cast<uint32_t>(first);
            g.blocks[b].node_count = static_cast<uint32_t>(end - first);
        });

    // --- Mean edge length (typical element size) ---
    // Parallel partial sums (per-cell geometry has tens of millions of edges); sqrt instead
    // of the 3-argument std::hypot, which is several times slower and not needed here.
    const size_t num_edges = g.edge_vertices.size() / 2;
    std::vector<double> partial(parallel::thread_count(), 0.0);
    parallel::for_chunks(num_edges, [&](size_t begin, size_t end, size_t chunk) {
        double sum = 0.0;
        for (size_t i = begin; i < end; ++i)
        {
            const auto& a = g.edge_vertices[2 * i].position;
            const auto& b = g.edge_vertices[2 * i + 1].position;
            const double dx = a[0] - b[0], dy = a[1] - b[1], dz = a[2] - b[2];
            sum += std::sqrt(dx * dx + dy * dy + dz * dz);
        }
        partial[chunk] = sum;
    });
    double edge_sum = 0.0;
    for (double s : partial)
        edge_sum += s;
    if (num_edges > 0)
        g.mean_edge_length = static_cast<float>(edge_sum / double(num_edges));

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

std::vector<uint32_t> topology_faces(const RenderGeometry& geometry, const MeshTopology& topology)
{
    std::vector<uint32_t> result(geometry.face_count(), no_id);
    parallel::for_each_index(
        geometry.face_count(),
        [&](size_t f) {
            const CellRef cell = geometry.face_cells[f];
            const uint32_t element = topology.element_id(cell);
            if (element >= topology.num_elements())
                return;
            const auto [first, end] = geometry.face_vertices(f);
            std::array<int64_t, max_face_nodes> nodes{};
            size_t n = 0;
            for (uint32_t v = first; v < end && n < nodes.size(); ++v)
                nodes[n++] = geometry.surface_vertex_node[v];
            if (const auto face = topology.find_face(element, std::span(nodes.data(), n)))
                result[f] = *face;
        },
        4096);
    return result;
}

} // namespace mesh_tools::proc

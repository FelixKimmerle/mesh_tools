#include "mesh_geometry.hpp"

#include "core/cell_geometry.hpp"
#include "core/triangulation.hpp"
#include "parallel/parallel.hpp"

#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>

namespace mesh_tools::viewer
{

using namespace proc;

namespace
{

// Groups edges / nodes by block (per-block draw ranges), within a block neighbors together (chunks).
// `position_of(item)`: where it is.
template <typename T, typename PositionOf> void sort_for_drawing(std::vector<T>& items, PositionOf&& position_of)
{
    std::vector<Eigen::Vector3f> positions(items.size());
    parallel::for_each_index(items.size(), [&](size_t i) { positions[i] = position_of(items[i]); });
    const std::vector<uint32_t> order = spatial_order(positions);
    std::vector<T> sorted(items.size());
    parallel::for_each_index(items.size(), [&](size_t i) { sorted[i] = items[order[i]]; });
    items.swap(sorted);
    auto by_block = [](const T& a, const T& b) { return a.cell.block < b.cell.block; };
    if (!std::is_sorted(items.begin(), items.end(), by_block))
    {
        std::stable_sort(items.begin(), items.end(), by_block);
    }
}

// The normals of the faces at every node, as a cone: axis and the cosine of its angle.
struct NodeCones
{
    std::vector<Eigen::Vector4f> cones; // empty: unknown

    // `num_points`: of the mesh.
    NodeCones(const MeshGeometry& g, size_t num_points) : cones(num_points, Eigen::Vector4f(0.0f, 0.0f, 0.0f, 1.0f))
    {
        const auto position = [&](uint32_t index) {
            const auto& p = g.surface_vertices[g.surface_indices[index]].position;
            return Eigen::Vector3f(p[0], p[1], p[2]);
        };
        std::vector<Eigen::Vector3f> normals(g.surface_indices.size() / 3);
        parallel::for_each_index(normals.size(), [&](size_t t) {
            const Eigen::Vector3f a = position(uint32_t(3 * t));
            const Eigen::Vector3f n = (position(uint32_t(3 * t + 1)) - a).cross(position(uint32_t(3 * t + 2)) - a);
            normals[t] = n.norm() > 0.0f ? Eigen::Vector3f(n.normalized()) : Eigen::Vector3f(n);
        });
        const auto cone_at = [&](size_t index) -> Eigen::Vector4f& {
            return cones[g.surface_vertex_node[g.surface_indices[index]]];
        };
        for (size_t i = 0; i < g.surface_indices.size(); ++i)
        {
            cone_at(i).head<3>() += normals[i / 3];
        }
        parallel::for_each_index(cones.size(), [&](size_t n) {
            const float length = cones[n].head<3>().norm();
            cones[n].head<3>() *= length > 0.0f ? 1.0f / length : 0.0f;
        });
        for (size_t i = 0; i < g.surface_indices.size(); ++i)
        {
            const Eigen::Vector3f& normal = normals[i / 3];
            if (!normal.isZero(0.0f))
            {
                Eigen::Vector4f& cone = cone_at(i);
                cone.w() = std::min(cone.w(), normal.dot(cone.head<3>()));
            }
        }
    }

    // The cone around those of `nodes(k)`, k < count.
    template <typename NodeAt> void around(DrawChunk& chunk, size_t count, NodeAt&& node_at) const
    {
        Eigen::Vector3f axis = Eigen::Vector3f::Zero();
        for (size_t k = 0; k < count; ++k)
        {
            axis += cones[size_t(node_at(k))].template head<3>();
        }
        if (!(axis.norm() > 0.0f))
        {
            return;
        }
        chunk.axis = axis.normalized();
        float angle = 0.0f; // the largest one
        for (size_t k = 0; k < count; ++k)
        {
            const Eigen::Vector4f& cone = cones[size_t(node_at(k))];
            angle = std::max(angle, std::acos(std::clamp(cone.head<3>().dot(chunk.axis), -1.0f, 1.0f)) +
                                        std::acos(std::clamp(cone.w(), -1.0f, 1.0f)));
        }
        chunk.cos_angle = std::cos(std::min(angle, 3.14159265f));
    }
};

// Chunks of `count` items that `block_of(i)` groups, `vertices` draw vertices each.
template <typename BlockOf> std::vector<DrawChunk> make_chunks(size_t count, uint32_t vertices, BlockOf&& block_of)
{
    std::vector<DrawChunk> chunks;
    for (size_t i = 0; i < count; ++i)
    {
        if (chunks.empty() || chunks.back().block != block_of(i) || chunks.back().count == vertices * chunk_size)
        {
            DrawChunk& chunk = chunks.emplace_back();
            chunk.first = uint32_t(vertices * i);
            chunk.block = block_of(i);
        }
        chunks.back().count += vertices;
    }
    return chunks;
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
        {
            ++end;
        }
        fn(block, first, end);
        first = end;
    }
}

} // namespace

MeshGeometry build_mesh_geometry(const Mesh64& mesh, TopologyMode mode, const Eigen::Vector3d& origin,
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
    {
        std::stable_sort(topo.faces.begin(), topo.faces.end(), by_cell);
    }
    const auto place_of = [&](int64_t node) { return Eigen::Vector3f((point(mesh, node) - origin).cast<float>()); };
    sort_for_drawing(topo.edges, [&](const Edge& e) {
        return Eigen::Vector3f(0.5f * (place_of(e.nodes[0]) + place_of(e.nodes[1])));
    });
    sort_for_drawing(topo.nodes, [&](const Node& n) { return place_of(n.node); });

    if (num_points(mesh) > std::numeric_limits<uint32_t>::max())
    {
        throw std::runtime_error("Mesh too large for 32-bit node ids.");
    }

    auto to_float = [&](const Eigen::Vector3d& p) {
        const Eigen::Vector3d r = p - origin;
        return std::array<float, 3>{float(r.x()), float(r.y()), float(r.z())};
    };
    auto center_of = [&](CellRef c) { return centers[c.block][c.cell]; };

    MeshGeometry g;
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
    {
        throw std::runtime_error("Mesh too large for 32-bit indices.");
    }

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
            {
                for (uint8_t k : tris.triangles[t])
                {
                    *out++ = base + k;
                }
            }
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
        const auto a = to_float(point(mesh, e.nodes[0])), b = to_float(point(mesh, e.nodes[1]));
        g.edge_vertices[2 * i] = {a, c, b};
        g.edge_vertices[2 * i + 1] = {b, c, a};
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
        const auto p = to_float(point(mesh, n.node));
        g.node_vertices[i] = {p, to_float(center_of(n.cell)), p};
    });
    for_each_block_run(
        topo.nodes.size(), [&](size_t i) { return topo.nodes[i].cell.block; },
        [&](uint32_t b, size_t first, size_t end) {
            g.blocks[b].first_node = static_cast<uint32_t>(first);
            g.blocks[b].node_count = static_cast<uint32_t>(end - first);
        });

    // --- Chunks: what is where, for leaving out what does not show ---
    report(progress, "Preparing to draw", 0.9f);
    g.display = build_display_surface(g);
    g.edge_chunks = make_chunks(topo.edges.size(), 2, [&](size_t i) { return topo.edges[i].cell.block; });
    g.node_chunks = make_chunks(topo.nodes.size(), 1, [&](size_t i) { return topo.nodes[i].cell.block; });
    const bool volume_cells_only = std::all_of(g.face_cells.begin(), g.face_cells.end(), [&](const CellRef& c) {
        return mesh.cell_blocks[c.block].element_type.dim == 3;
    });
    g.closed = mode == TopologyMode::Boundary && is_closed_surface(g, volume_cells_only);
    const std::optional<NodeCones> cones =
        g.closed ? std::optional<NodeCones>(std::in_place, g, size_t(num_points(mesh))) : std::nullopt;
    parallel::for_each_index(
        g.edge_chunks.size(),
        [&](size_t c) {
            DrawChunk& chunk = g.edge_chunks[c];
            const auto vec = [](const std::array<float, 3>& a) { return Eigen::Vector3f(a[0], a[1], a[2]); };
            for (uint32_t v = chunk.first; v < chunk.first + chunk.count; v += 2)
            {
                const WireVertex& e = g.edge_vertices[v];
                chunk.extend(e.position);
                chunk.extend(e.other);
                chunk.extend(e.center);
                const Eigen::Vector3f a = vec(e.position);
                chunk.max_area2 = std::max(chunk.max_area2, (vec(e.other) - a).cross(vec(e.center) - a).norm());
            }
            // (a line element may bridge a gap anywhere: its ends do not tell from where it shows)
            if (cones && mesh.cell_blocks[chunk.block].element_type.dim >= 2)
            {
                cones->around(chunk, chunk.count,
                              [&](size_t k) { return topo.edges[(chunk.first + k) / 2].nodes[(chunk.first + k) % 2]; });
            }
        },
        8);
    parallel::for_each_index(
        g.node_chunks.size(),
        [&](size_t c) {
            DrawChunk& chunk = g.node_chunks[c];
            for (uint32_t v = chunk.first; v < chunk.first + chunk.count; ++v)
            {
                chunk.extend(g.node_vertices[v].position);
                chunk.extend(g.node_vertices[v].center);
            }
            if (cones)
            {
                cones->around(chunk, chunk.count, [&](size_t k) { return topo.nodes[chunk.first + k].node; });
            }
        },
        8);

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
    {
        edge_sum += s;
    }
    if (num_edges > 0)
    {
        g.edge_length = static_cast<float>(edge_sum / double(num_edges));
    }

    report(progress, "Done", 1.0f);
    return g;
}

std::shared_ptr<const SurfaceBvh> build_surface_bvh(const MeshGeometry& g)
{
    auto result = std::make_shared<SurfaceBvh>();
    // Groups: runs of faces of the same cell (faces are sorted by cell).
    std::vector<uint32_t> group_first_face;
    for (size_t f = 0; f < g.face_cells.size(); ++f)
    {
        if (f == 0 || !(g.face_cells[f] == g.face_cells[f - 1]))
        {
            group_first_face.push_back(static_cast<uint32_t>(f));
        }
    }
    const size_t groups = group_first_face.size();
    result->group_first_triangle.resize(groups + 1);
    for (size_t k = 0; k < groups; ++k)
    {
        result->group_first_triangle[k] = g.face_first_index[group_first_face[k]] / 3;
    }
    result->group_first_triangle[groups] = static_cast<uint32_t>(g.surface_indices.size() / 3);

    auto vec = [](const std::array<float, 3>& a) { return Eigen::Vector3f(a[0], a[1], a[2]); };
    std::vector<spatial::Aabb> boxes(groups);
    parallel::for_each_index(groups, [&](size_t k) {
        for (uint32_t t = result->group_first_triangle[k]; t < result->group_first_triangle[k + 1]; ++t)
        {
            for (int v = 0; v < 3; ++v)
            {
                boxes[k].extend(vec(g.surface_vertices[g.surface_indices[3 * t + v]].position));
            }
        }
        if (result->group_first_triangle[k] < result->group_first_triangle[k + 1]) // shrink target
        {
            boxes[k].extend(vec(g.surface_vertices[g.surface_indices[3 * result->group_first_triangle[k]]].center));
        }
    });
    result->bvh = spatial::Bvh(boxes);
    return result;
}

std::vector<uint32_t> MeshGeometry::compute_face_ids(const MeshTopology& topology) const
{
    std::vector<uint32_t> result(face_count(), no_id);
    parallel::for_each_index(
        face_count(),
        [&](size_t f) {
            const CellRef cell = face_cells[f];
            const uint32_t element = topology.element_id(cell);
            if (element >= topology.num_elements())
            {
                return;
            }
            const auto [first, end] = face_vertices(f);
            std::array<int64_t, max_face_nodes> nodes{};
            size_t n = 0;
            for (uint32_t v = first; v < end && n < nodes.size(); ++v)
            {
                nodes[n++] = surface_vertex_node[v];
            }
            if (const auto face = topology.find_face(element, std::span(nodes.data(), n)))
            {
                result[f] = *face;
            }
        },
        4096);
    return result;
}

uint32_t MeshGeometry::topology_face(uint32_t face, const MeshTopology&, const std::vector<uint32_t>* face_ids) const
{
    return face_ids && face < face_ids->size() ? (*face_ids)[face] : no_id;
}

namespace
{
Eigen::Vector3f to_vec(const std::array<float, 3>& a)
{
    return {a[0], a[1], a[2]};
}
} // namespace

FaceGeometry::Loop MeshGeometry::face_loop(uint32_t face, float shrink) const
{
    Loop loop;
    const auto [first, end] = face_vertices(face);
    for (uint32_t v = first; v < end && loop.size < loop.nodes.size(); ++v, ++loop.size)
    {
        const Eigen::Vector3f c = to_vec(surface_vertices[v].center);
        loop.nodes[loop.size] = surface_vertex_node[v];
        loop.points[loop.size] = c + (to_vec(surface_vertices[v].position) - c) * shrink;
    }
    return loop;
}

const SurfaceBvh* MeshGeometry::bvh() const
{
    if (!m_bvh)
    {
        return nullptr;
    }
    std::call_once(m_bvh->once, [&] { m_bvh->bvh = build_surface_bvh(*this); });
    return m_bvh->bvh.get();
}

std::optional<FaceGeometry::Hit> MeshGeometry::closest_hit(const spatial::Ray& ray, float shrink,
                                                           std::span<const uint8_t> visible_blocks) const
{
    const SurfaceBvh* bvh = this->bvh();
    if (!bvh)
    {
        return std::nullopt;
    }
    auto test = [&](uint32_t triangle, const spatial::Ray& r) -> std::optional<float> {
        const uint32_t i0 = surface_indices[3 * triangle];
        if (!block_shown(visible_blocks, face_cells[surface_vertex_face[i0]].block))
        {
            return std::nullopt;
        }
        // The exploded-view shrink, exactly like the vertex shader.
        const Eigen::Vector3f c = to_vec(surface_vertices[i0].center);
        auto vertex = [&](int k) {
            const Eigen::Vector3f p = to_vec(surface_vertices[surface_indices[3 * triangle + k]].position);
            return Eigen::Vector3f(c + (p - c) * shrink);
        };
        const auto hit = spatial::intersect_triangle(r, vertex(0), vertex(1), vertex(2));
        return hit ? std::optional<float>(hit->t) : std::nullopt;
    };
    const auto hit = bvh->closest_hit(ray, test);
    if (!hit)
    {
        return std::nullopt;
    }
    return Hit{surface_vertex_face[surface_indices[3 * hit->triangle]], hit->t};
}

bool MeshGeometry::query_cells(const spatial::Aabb& box, const std::function<bool(uint32_t, uint32_t)>& visit) const
{
    const SurfaceBvh* bvh = this->bvh();
    if (!bvh)
    {
        return true;
    }
    return bvh->bvh.query(box, [&](uint32_t group) {
        const uint32_t t0 = bvh->group_first_triangle[group], t1 = bvh->group_first_triangle[group + 1];
        if (t0 >= t1)
        {
            return true;
        }
        const uint32_t first = surface_vertex_face[surface_indices[3 * t0]];
        const uint32_t last = surface_vertex_face[surface_indices[3 * (t1 - 1)]];
        return visit(first, last + 1);
    });
}

} // namespace mesh_tools::viewer

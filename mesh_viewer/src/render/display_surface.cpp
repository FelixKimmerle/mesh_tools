#include "display_surface.hpp"

#include "mesh_geometry.hpp"
#include "parallel/parallel.hpp"

#include <algorithm>
#include <atomic>
#include <bit>
#include <cmath>
#include <mutex>
#include <numeric>
#include <utility>

namespace mesh_tools::viewer
{

namespace
{

Eigen::Vector3f to_vec(const std::array<float, 3>& a)
{
    return {a[0], a[1], a[2]};
}

// A unit vector in two numbers: the octahedron |x| + |y| + |z| = 1, its lower half folded outward.
// All four corners are (0, 0, -1); (-1, -1) stands for "no normal" (a face without area).
std::array<int16_t, 2> pack_normal(const std::array<float, 3>& normal)
{
    const float sum = std::abs(normal[0]) + std::abs(normal[1]) + std::abs(normal[2]);
    if (!(sum > 0.0f))
    {
        return {-32767, -32767};
    }
    float x = normal[0] / sum, y = normal[1] / sum;
    if (normal[2] < 0.0f)
    {
        const float fx = (1.0f - std::abs(y)) * (x < 0.0f ? -1.0f : 1.0f);
        const float fy = (1.0f - std::abs(x)) * (y < 0.0f ? -1.0f : 1.0f);
        x = fx;
        y = fy;
    }
    std::array<int16_t, 2> packed = {int16_t(std::lround(x * 32767.0f)), int16_t(std::lround(y * 32767.0f))};
    if (packed[0] == -32767 && packed[1] == -32767)
    {
        packed = {32767, 32767};
    }
    return packed;
}

// The vertices of the group being built, by mesh node.
class NodeTable
{
  public:
    static constexpr uint32_t none = 0xffffffffu;
    struct Entry
    {
        uint32_t node = none;
        uint32_t latest = none; // the vertex of this node made last
        uint32_t free = none;   // the one that no face owns yet
    };

    explicit NodeTable(size_t max_nodes) : m_entries(std::bit_ceil(2 * max_nodes + 1))
    {
    }

    Entry& operator[](uint32_t node)
    {
        const size_t mask = m_entries.size() - 1;
        size_t i = (node * 0x9e3779b1u) & mask;
        while (m_entries[i].node != node && m_entries[i].node != none)
        {
            i = (i + 1) & mask;
        }
        m_entries[i].node = node;
        return m_entries[i];
    }

  private:
    std::vector<Entry> m_entries;
};

// Chunks that share their vertices: their indices fit into 16 bits.
struct Group
{
    size_t first_chunk = 0, end_chunk = 0;
    std::vector<DisplayVertex> vertices;
    std::vector<uint32_t> source;
};
constexpr size_t chunks_per_group = 16;
static_assert(chunks_per_group * 3 * chunk_size < 65535);

} // namespace

DisplaySurface build_display_surface(const MeshGeometry& g)
{
    DisplaySurface out;
    const size_t num_faces = g.face_cells.size();
    if (num_faces == 0)
    {
        return out;
    }

    // Faces: block by block (they are drawn separately), neighbors together.
    std::vector<Eigen::Vector3f> middle(num_faces);
    parallel::for_each_index(num_faces, [&](size_t f) {
        const auto [first, end] = g.index_range(f, f + 1);
        Eigen::Vector3f sum = Eigen::Vector3f::Zero();
        for (uint32_t i = first; i < end; ++i)
        {
            sum += to_vec(g.surface_vertices[g.surface_indices[i]].position);
        }
        middle[f] = first < end ? Eigen::Vector3f(sum / float(end - first)) : sum;
    });
    std::vector<uint32_t> order = spatial_order(middle);
    middle = {};
    if (g.face_cells.front().block != g.face_cells.back().block) // (faces are sorted by block)
    {
        std::vector<uint32_t> next(g.blocks.size() + 1, 0), sorted(num_faces);
        for (const proc::CellRef& c : g.face_cells)
        {
            ++next[c.block + 1];
        }
        std::partial_sum(next.begin(), next.end(), next.begin());
        for (uint32_t f : order)
        {
            sorted[next[g.face_cells[f].block]++] = f;
        }
        order.swap(sorted);
    }

    // Chunks, and which faces are in them.
    std::vector<size_t> chunk_first_face;
    std::vector<Group> groups;
    uint32_t next_index = 0;
    for (size_t i = 0; i < num_faces; ++i)
    {
        const uint32_t block = g.face_cells[order[i]].block;
        const auto [first, end] = g.index_range(order[i], order[i] + 1);
        const uint32_t count = end - first;
        const bool new_block = out.chunks.empty() || out.chunks.back().block != block;
        if (new_block || out.chunks.back().count + count > 3 * chunk_size)
        {
            if (new_block || groups.back().end_chunk - groups.back().first_chunk == chunks_per_group)
            {
                groups.push_back({out.chunks.size(), out.chunks.size(), {}, {}});
            }
            ++groups.back().end_chunk;
            chunk_first_face.push_back(i);
            DrawChunk& chunk = out.chunks.emplace_back();
            chunk.first = next_index;
            chunk.block = block;
        }
        out.chunks.back().count += count;
        next_index += count;
    }
    chunk_first_face.push_back(num_faces);
    out.indices.resize(next_index);

    // Vertices and indices, one group independent of the other.
    parallel::for_each_index(
        groups.size(),
        [&](size_t group_index) {
            Group& group = groups[group_index];
            NodeTable nodes((group.end_chunk - group.first_chunk) * 3 * chunk_size);
            const auto add = [&](uint32_t corner) {
                group.vertices.push_back({g.surface_vertices[corner].position, {-32767, -32767}});
                group.source.push_back(corner);
                return uint32_t(group.vertices.size() - 1);
            };
            for (size_t c = group.first_chunk; c < group.end_chunk; ++c)
            {
                DrawChunk& chunk = out.chunks[c];
                uint16_t* write = out.indices.data() + chunk.first;
                Eigen::Vector3f axis = Eigen::Vector3f::Zero();
                for (size_t i = chunk_first_face[c]; i < chunk_first_face[c + 1]; ++i)
                {
                    const auto [first, end] = g.index_range(order[i], order[i] + 1);
                    const auto node_of = [&](uint32_t index) {
                        return g.surface_vertex_node[g.surface_indices[index]];
                    };
                    uint32_t owned = NodeTable::none; // the vertex with this face's normal
                    uint32_t owned_node = NodeTable::none;
                    for (uint32_t t = first; t < end; t += 3)
                    {
                        // Its first corner: one that all triangles of the face have, if there is any, and
                        // that is still free, if there is any.
                        int turn = -1;
                        for (int k = 0; k < 3 && owned != NodeTable::none; ++k)
                        {
                            turn = node_of(t + k) == owned_node ? k : turn;
                        }
                        if (turn < 0)
                        {
                            int best = -1;
                            for (int k = 0; k < 3; ++k)
                            {
                                bool in_all = true;
                                for (uint32_t u = t + 3; u < end; u += 3)
                                {
                                    in_all =
                                        in_all && (node_of(u) == node_of(t + k) || node_of(u + 1) == node_of(t + k) ||
                                                   node_of(u + 2) == node_of(t + k));
                                }
                                const bool free = nodes[node_of(t + k)].free != NodeTable::none;
                                const int score = (in_all ? 2 : 0) + (free ? 1 : 0);
                                if (score > best)
                                {
                                    best = score;
                                    turn = k;
                                }
                            }
                            const uint32_t corner = g.surface_indices[t + turn];
                            NodeTable::Entry& entry = nodes[node_of(t + turn)];
                            if (entry.free == NodeTable::none)
                            {
                                entry.latest = add(corner);
                                owned = entry.latest;
                            }
                            else
                            {
                                owned = std::exchange(entry.free, NodeTable::none);
                            }
                            owned_node = node_of(t + turn);
                            group.source[owned] = corner;
                            group.vertices[owned].normal = pack_normal(g.surface_vertices[corner].normal);
                        }
                        *write++ = uint16_t(owned);
                        for (int k = 1; k < 3; ++k)
                        {
                            const uint32_t index = t + uint32_t((turn + k) % 3);
                            NodeTable::Entry& entry = nodes[node_of(index)];
                            if (entry.latest == NodeTable::none)
                            {
                                entry.latest = entry.free = add(g.surface_indices[index]);
                            }
                            *write++ = uint16_t(entry.latest);
                        }

                        const Eigen::Vector3f a = to_vec(g.surface_vertices[g.surface_indices[t]].position);
                        const Eigen::Vector3f b = to_vec(g.surface_vertices[g.surface_indices[t + 1]].position);
                        const Eigen::Vector3f d = to_vec(g.surface_vertices[g.surface_indices[t + 2]].position);
                        for (int k = 0; k < 3; ++k)
                        {
                            chunk.extend(g.surface_vertices[g.surface_indices[t + k]].position);
                        }
                        const Eigen::Vector3f normal = (b - a).cross(d - a);
                        axis += normal.norm() > 0.0f ? Eigen::Vector3f(normal.normalized()) : normal;
                    }
                }

                // The cone of the triangles' normals.
                if (axis.norm() > 0.0f)
                {
                    chunk.axis = axis.normalized();
                    chunk.cos_angle = 1.0f;
                    const auto position = [&](uint32_t index) {
                        return to_vec(group.vertices[out.indices[index]].position);
                    };
                    for (uint32_t t = chunk.first; t < chunk.first + chunk.count; t += 3)
                    {
                        const Eigen::Vector3f a = position(t);
                        const Eigen::Vector3f normal = (position(t + 1) - a).cross(position(t + 2) - a);
                        const float length = normal.norm();
                        if (length > 0.0f)
                        {
                            chunk.cos_angle = std::min(chunk.cos_angle, normal.dot(chunk.axis) / length);
                        }
                    }
                }
            }
        },
        1);

    size_t num_vertices = 0;
    for (const Group& group : groups)
    {
        num_vertices += group.vertices.size();
    }
    out.vertices.reserve(num_vertices);
    out.source.reserve(num_vertices);
    for (const Group& group : groups)
    {
        for (size_t c = group.first_chunk; c < group.end_chunk; ++c)
        {
            out.chunks[c].vertex_offset = int32_t(out.vertices.size());
        }
        out.vertices.insert(out.vertices.end(), group.vertices.begin(), group.vertices.end());
        out.source.insert(out.source.end(), group.source.begin(), group.source.end());
    }
    return out;
}

namespace
{

uint64_t mix(uint64_t v) // (splitmix64)
{
    v += 0x9e3779b97f4a7c15u;
    v = (v ^ (v >> 30)) * 0xbf58476d1ce4e5b9u;
    v = (v ^ (v >> 27)) * 0x94d049bb133111ebu;
    return v ^ (v >> 31);
}

// Nodes are told apart by where they are: files often repeat them, for every triangle (STL) or along
// the seams of patches.
uint64_t place_of(const std::array<float, 3>& p)
{
    const auto bits = [](float v) { return uint64_t(std::bit_cast<uint32_t>(v + 0.0f)); }; // (-0 -> 0)
    return mix(mix(bits(p[0]) | bits(p[1]) << 32) ^ bits(p[2]));
}

} // namespace

bool is_closed_surface(const MeshGeometry& g, bool volume_cells_only)
{
    const size_t num_corners = g.surface_vertices.size(), num_triangles = g.surface_indices.size() / 3;
    if (num_triangles == 0)
    {
        return false;
    }
    std::vector<uint64_t> place(num_corners);
    parallel::for_each_index(num_corners, [&](size_t v) { place[v] = place_of(g.surface_vertices[v].position); });

    // Calls use(edge, forward) for the three edges of a triangle; `edge` is a random number that all
    // triangles at this edge agree on.
    const auto for_edges = [&](size_t t, auto&& use) {
        for (size_t k = 0; k < 3; ++k)
        {
            const uint64_t a = place[g.surface_indices[3 * t + k]];
            const uint64_t b = place[g.surface_indices[3 * t + (k + 1) % 3]];
            if (a != b)
            {
                use(mix(std::min(a, b) ^ mix(std::max(a, b))), a < b);
            }
        }
    };

    // No hole and no flipped face: every edge is passed as often in one direction as in the other. The
    // sum of the numbers of all edges, negative in one direction, is 0 then, and practically never else.
    std::vector<uint64_t> partial(parallel::thread_count(), 0);
    parallel::for_chunks(num_triangles, [&](size_t begin, size_t end, size_t part) {
        uint64_t sum = 0;
        for (size_t t = begin; t < end; ++t)
        {
            for_edges(t, [&](uint64_t edge, bool forward) { sum += forward ? edge : 0 - edge; });
        }
        partial[part] = sum;
    });
    if (std::accumulate(partial.begin(), partial.end(), uint64_t(0)) != 0)
    {
        return false;
    }
    if (volume_cells_only)
    {
        return true; // around volume cells the faces look away from their cells (build_mesh_geometry())
    }

    // Surface cells: every connected part has to have a positive volume, otherwise it is inside out and
    // shows the back of its faces. Parts are connected over edges; where more than two faces meet in one,
    // there is no telling what belongs together.
    std::vector<uint32_t> parent(num_triangles);
    std::iota(parent.begin(), parent.end(), 0u);
    const auto root = [&](uint32_t t) {
        while (parent[t] != t)
        {
            t = parent[t] = parent[parent[t]];
        }
        return t;
    };
    std::atomic<bool> two_faces_each = true;
    std::mutex mutex;
    const size_t parts = std::max<size_t>(num_triangles / 500'000, parallel::thread_count());
    parallel::for_each_index(
        parts,
        [&](size_t part) {
            std::vector<std::pair<uint64_t, uint32_t>> uses; // edge, triangle
            uses.reserve(3 * num_triangles / parts * 5 / 4);
            for (size_t t = 0; t < num_triangles && two_faces_each; ++t)
            {
                for_edges(t, [&](uint64_t edge, bool) {
                    if (edge % parts == part)
                    {
                        uses.emplace_back(edge, uint32_t(t));
                    }
                });
            }
            std::sort(uses.begin(), uses.end());
            for (size_t i = 0; i < uses.size(); i += 2)
            {
                if (i + 1 == uses.size() || uses[i].first != uses[i + 1].first ||
                    (i + 2 < uses.size() && uses[i].first == uses[i + 2].first))
                {
                    two_faces_each = false;
                    return;
                }
            }
            std::lock_guard lock(mutex);
            for (size_t i = 0; i < uses.size(); i += 2)
            {
                const uint32_t a = root(uses[i].second), b = root(uses[i + 1].second);
                parent[std::max(a, b)] = std::min(a, b);
            }
        },
        1);
    if (!two_faces_each)
    {
        return false;
    }
    std::vector<double> volume(num_triangles, 0.0);
    for (uint32_t t = 0; t < num_triangles; ++t)
    {
        const auto corner = [&](size_t k) {
            return Eigen::Vector3d(to_vec(g.surface_vertices[g.surface_indices[3 * t + k]].position).cast<double>());
        };
        volume[root(t)] += corner(0).dot(corner(1).cross(corner(2)));
    }
    for (uint32_t t = 0; t < num_triangles; ++t)
    {
        if (parent[t] == t && !(volume[t] > 0.0))
        {
            return false;
        }
    }
    return true;
}

} // namespace mesh_tools::viewer

#include "mesh_topology.hpp"

#include "bucket_sort.hpp"
#include "element_topology.hpp"
#include "parallel/parallel.hpp"

#include <algorithm>
#include <atomic>
#include <stdexcept>

namespace mesh_tools::proc
{

CellRef MeshTopology::element_cell(uint32_t element) const
{
    const auto it = std::upper_bound(m_block_first.begin(), m_block_first.end(), uint64_t(element));
    const uint32_t block = static_cast<uint32_t>(it - m_block_first.begin() - 1);
    return {block, element - m_block_first[block]};
}

std::optional<uint32_t> MeshTopology::find_face(uint32_t element, std::span<const int64_t> nodes) const
{
    for (uint32_t f : element_faces(element))
    {
        const auto fn = face_nodes(f);
        if (fn.size() != nodes.size())
        {
            continue;
        }
        bool all = true;
        for (int64_t n : nodes)
        {
            all = all && std::find(fn.begin(), fn.end(), static_cast<uint32_t>(n)) != fn.end();
        }
        if (all)
        {
            return f;
        }
    }
    return std::nullopt;
}

std::optional<uint32_t> MeshTopology::find_edge(uint32_t element, int64_t a, int64_t b) const
{
    for (uint32_t e : element_edges(element))
    {
        const auto [x, y] = m_edge_nodes[e];
        if ((x == uint32_t(a) && y == uint32_t(b)) || (x == uint32_t(b) && y == uint32_t(a)))
        {
            return e;
        }
    }
    return std::nullopt;
}

namespace
{

// Candidates of one entity dimension: one per (element, local sub-element).
struct Candidates
{
    detail::EntityLayout layout;
    std::vector<uint32_t> entity;      // entity id per candidate
    std::vector<uint32_t> first_of;    // per entity: the candidate that numbered it
    std::vector<uint32_t> original_of; // per entity: candidate of the original element, or no_id
    // Per block: sub_elements(type, dim) (the element itself when its dimension is `dim`).
    // Looked up once: sub_elements() locks a global cache, far too slow per candidate.
    std::vector<std::span<const SubElement>> tables;

    // Local sub-element `local` of the element of `block` that a candidate stands for.
    const SubElement& sub_element(uint32_t block, uint32_t local) const
    {
        return tables[block][local]; // local is 0 for elements of dimension `dim` (one candidate each)
    }
};

std::vector<std::span<const SubElement>> sub_element_tables(const Mesh64& mesh, uint8_t dim)
{
    std::vector<std::span<const SubElement>> tables(mesh.cell_blocks.size());
    for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
    {
        if (mesh.cell_blocks[b].element_type.dim >= dim)
        {
            tables[b] = sub_elements(mesh.cell_blocks[b].element_type, dim);
        }
    }
    return tables;
}

// De-duplicates the dim-dimensional sub-entities of all elements.
Candidates dedup(const Mesh64& mesh, uint8_t dim)
{
    Candidates c{detail::EntityLayout(mesh,
                                      [dim](const Mesh64::CellBlock& block) {
                                          const ElementType& t = block.element_type;
                                          if (t.dim < dim)
                                          {
                                              return size_t(0);
                                          }
                                          return t.dim == dim ? size_t(1) : sub_elements(t, dim).size();
                                      }),
                 {},
                 {},
                 {},
                 sub_element_tables(mesh, dim)};
    const size_t n = c.layout.total;

    auto nodes_of = [&](size_t i, std::array<int64_t, max_element_nodes>& out) {
        const auto e = c.layout.decode(i);
        const auto& block = mesh.cell_blocks[e.block];
        const SubElement& s = c.sub_element(e.block, e.local);
        const auto cell = cell_nodes(block, e.cell);
        for (uint8_t k = 0; k < s.num_nodes; ++k)
        {
            out[k] = cell[s.nodes[k]];
        }
        return s.num_nodes;
    };

    const detail::Buckets buckets = detail::bucket_by_node(n, num_points(mesh), [&](size_t i) {
        std::array<int64_t, max_element_nodes> nodes;
        const uint8_t k = nodes_of(i, nodes);
        return *std::min_element(nodes.begin(), nodes.begin() + k);
    });

    // Per candidate: the first candidate with the same node set ("representative").
    std::vector<uint32_t> rep(n);
    std::vector<uint32_t> original(n, no_id); // on representatives: first original candidate
    parallel::for_chunks(
        num_points(mesh),
        [&](size_t node_begin, size_t node_end, size_t) {
            std::vector<std::pair<std::array<int64_t, max_element_nodes>, uint32_t>> group;
            for (size_t node = node_begin; node < node_end; ++node)
            {
                group.clear();
                for (uint32_t k = buckets.offsets[node]; k < buckets.offsets[node + 1]; ++k)
                {
                    std::array<int64_t, max_element_nodes> key;
                    key.fill(-1);
                    const uint8_t m = nodes_of(buckets.items[k], key);
                    std::sort(key.begin(), key.begin() + m);
                    group.emplace_back(key, buckets.items[k]);
                }
                std::sort(group.begin(), group.end()); // by key, then candidate order
                for (size_t a = 0; a < group.size();)
                {
                    size_t b = a;
                    const uint32_t first = group[a].second;
                    for (; b < group.size() && group[b].first == group[a].first; ++b)
                    {
                        const uint32_t cand = group[b].second;
                        rep[cand] = first;
                        const auto e = c.layout.decode(cand);
                        if (original[first] == no_id && mesh.cell_blocks[e.block].element_type.dim == dim)
                        {
                            original[first] = cand;
                        }
                    }
                    a = b;
                }
            }
        },
        1024);

    // Entity ids in the order of their representatives (= element order).
    std::vector<uint32_t> id_of_rep(n, no_id);
    uint32_t next = 0;
    for (size_t i = 0; i < n; ++i)
    {
        if (rep[i] == i)
        {
            id_of_rep[i] = next++;
            c.first_of.push_back(static_cast<uint32_t>(i));
            c.original_of.push_back(original[i]);
        }
    }
    c.entity.resize(n);
    parallel::for_each_index(n, [&](size_t i) { c.entity[i] = id_of_rep[rep[i]]; });
    return c;
}

std::vector<uint64_t> layout_offsets(const Mesh64& mesh, const detail::EntityLayout& layout,
                                     const std::vector<uint64_t>& block_first)
{
    // Elements of skipped blocks (unsupported / too low dimension) have no candidates.
    const uint64_t num_elements = block_first.back();
    std::vector<uint64_t> offsets(num_elements + 1, 0);
    std::vector<uint64_t> per_element(num_elements, 0);
    for (const auto& r : layout.ranges)
    {
        for (size_t c = 0; c < r.cells; ++c)
        {
            per_element[block_first[r.block] + c] = r.per_cell;
        }
    }
    for (size_t e = 0; e < num_elements; ++e)
    {
        offsets[e + 1] = offsets[e] + per_element[e];
    }
    (void)mesh;
    return offsets;
}

} // namespace

MeshTopology build_topology(const Mesh64& mesh, const ProgressFn& progress)
{
    if (num_points(mesh) >= no_id)
    {
        throw std::runtime_error("build_topology: too many points for 32-bit ids.");
    }
    MeshTopology t;

    // ---- Elements ----
    t.m_block_first.assign(mesh.cell_blocks.size() + 1, 0);
    for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
    {
        t.m_block_first[b + 1] = t.m_block_first[b] + num_cells(mesh.cell_blocks[b]);
    }
    if (t.m_block_first.back() >= no_id)
    {
        throw std::runtime_error("build_topology: too many elements for 32-bit ids.");
    }
    t.m_element_type.resize(t.m_block_first.back());
    for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
    {
        const ElementType& type = mesh.cell_blocks[b].element_type;
        auto it = std::find(t.m_types.begin(), t.m_types.end(), type);
        if (it == t.m_types.end())
        {
            it = t.m_types.insert(t.m_types.end(), type);
        }
        std::fill(t.m_element_type.begin() + t.m_block_first[b], t.m_element_type.begin() + t.m_block_first[b + 1],
                  static_cast<uint8_t>(it - t.m_types.begin()));
    }

    auto element_of = [&](const detail::EntityLayout& layout, uint32_t cand) {
        const auto e = layout.decode(cand);
        return static_cast<uint32_t>(t.m_block_first[e.block] + e.cell);
    };

    // ---- Faces ----
    report(progress, "Faces", 0.0f);
    {
        Candidates c = dedup(mesh, 2);
        const size_t num_faces = c.first_of.size();
        t.m_element_faces_offsets = layout_offsets(mesh, c.layout, t.m_block_first);
        t.m_element_faces = std::move(c.entity);
        t.m_face_nodes.resize(num_faces);
        t.m_face_element.resize(num_faces);
        parallel::for_each_index(num_faces, [&](size_t f) {
            // Node order of the original 2D element if there is one, else of the first volume element.
            const uint32_t cand = c.original_of[f] != no_id ? c.original_of[f] : c.first_of[f];
            const auto e = c.layout.decode(cand);
            const auto& block = mesh.cell_blocks[e.block];
            const SubElement& s = c.sub_element(e.block, e.local);
            const auto cell = cell_nodes(block, e.cell);
            std::array<uint32_t, 4> nodes{no_id, no_id, no_id, no_id};
            for (uint8_t k = 0; k < s.num_nodes; ++k)
            {
                nodes[k] = static_cast<uint32_t>(cell[s.nodes[k]]);
            }
            t.m_face_nodes[f] = nodes;
            t.m_face_element[f] = c.original_of[f] != no_id ? element_of(c.layout, c.original_of[f]) : no_id;
        });

        // Volume elements per face (CSR, in element order).
        report(progress, "Face adjacency", 0.3f);
        t.m_face_volumes_offsets.assign(num_faces + 1, 0);
        const size_t num_cands = t.m_element_faces.size();
        auto is_volume = [&](size_t cand) {
            return mesh.cell_blocks[c.layout.decode(cand).block].element_type.dim == 3;
        };
        // Parallel counting sort with atomic counters / cursors (the serial version was
        // dominated by cache misses); a face has few volumes, sorted afterwards to get
        // them in element order (deterministic).
        parallel::for_each_index(num_cands, [&](size_t i) {
            if (is_volume(i))
            {
                std::atomic_ref<uint64_t>(t.m_face_volumes_offsets[t.m_element_faces[i] + 1])
                    .fetch_add(1, std::memory_order_relaxed);
            }
        });
        for (size_t f = 0; f < num_faces; ++f)
        {
            t.m_face_volumes_offsets[f + 1] += t.m_face_volumes_offsets[f];
        }
        t.m_face_volumes.resize(t.m_face_volumes_offsets.back());
        std::vector<uint64_t> cursor(t.m_face_volumes_offsets.begin(), t.m_face_volumes_offsets.end() - 1);
        parallel::for_each_index(num_cands, [&](size_t i) {
            if (!is_volume(i))
            {
                return;
            }
            const uint64_t slot =
                std::atomic_ref<uint64_t>(cursor[t.m_element_faces[i]]).fetch_add(1, std::memory_order_relaxed);
            t.m_face_volumes[slot] = element_of(c.layout, static_cast<uint32_t>(i));
        });
        parallel::for_each_index(num_faces, [&](size_t f) {
            std::sort(t.m_face_volumes.begin() + t.m_face_volumes_offsets[f],
                      t.m_face_volumes.begin() + t.m_face_volumes_offsets[f + 1]);
        });
    }

    // ---- Edges ----
    report(progress, "Edges", 0.5f);
    {
        Candidates c = dedup(mesh, 1);
        const size_t num_edges = c.first_of.size();
        t.m_element_edges_offsets = layout_offsets(mesh, c.layout, t.m_block_first);
        t.m_element_edges = std::move(c.entity);
        t.m_edge_nodes.resize(num_edges);
        t.m_edge_element.resize(num_edges);
        parallel::for_each_index(num_edges, [&](size_t e) {
            const uint32_t cand = c.original_of[e] != no_id ? c.original_of[e] : c.first_of[e];
            const auto d = c.layout.decode(cand);
            const auto& block = mesh.cell_blocks[d.block];
            const SubElement& s = c.sub_element(d.block, d.local);
            const auto cell = cell_nodes(block, d.cell);
            t.m_edge_nodes[e] = {static_cast<uint32_t>(cell[s.nodes[0]]), static_cast<uint32_t>(cell[s.nodes[1]])};
            t.m_edge_element[e] = c.original_of[e] != no_id ? element_of(c.layout, c.original_of[e]) : no_id;
        });
    }

    // ---- Edges of faces ----
    report(progress, "Face edges", 0.8f);
    {
        const size_t num_faces = t.m_face_nodes.size();
        t.m_face_edges_offsets.assign(num_faces + 1, 0);
        for (size_t f = 0; f < num_faces; ++f)
        {
            t.m_face_edges_offsets[f + 1] = t.m_face_edges_offsets[f] + t.face_nodes(uint32_t(f)).size();
        }
        t.m_face_edges.assign(t.m_face_edges_offsets.back(), no_id);
        parallel::for_each_index(num_faces, [&](size_t f) {
            // Any element having the face knows the edge ids of its own edges.
            const uint32_t element =
                t.m_face_element[f] != no_id ? t.m_face_element[f] : t.face_volumes(uint32_t(f)).front();
            const SubElement face{
                t.face_type(uint32_t(f)), static_cast<uint8_t>(t.face_nodes(uint32_t(f)).size()), {0, 1, 2, 3}};
            const std::vector<uint8_t> loop = polygon_loop(face);
            const auto nodes = t.face_nodes(uint32_t(f));
            for (size_t k = 0; k < loop.size(); ++k)
            {
                const uint32_t a = nodes[loop[k]], b = nodes[loop[(k + 1) % loop.size()]];
                t.m_face_edges[t.m_face_edges_offsets[f] + k] = t.find_edge(element, a, b).value_or(no_id);
            }
        });
    }

    // ---- Vertex elements per node ----
    t.m_node_element.assign(num_points(mesh), no_id);
    for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
    {
        const auto& block = mesh.cell_blocks[b];
        if (block.element_type.dim != 0)
        {
            continue;
        }
        for (uint64_t c = 0; c < num_cells(block); ++c)
        {
            uint32_t& slot = t.m_node_element[cell_nodes(block, c)[0]];
            if (slot == no_id)
            {
                slot = static_cast<uint32_t>(t.m_block_first[b] + c);
            }
        }
    }
    report(progress, "Done", 1.0f);
    return t;
}

} // namespace mesh_tools::proc

#include "extraction.hpp"

#include "parallel/parallel.hpp"

#include <algorithm>
#include <atomic>
#include <format>
#include <limits>
#include <stdexcept>
#include <tuple>

namespace mesh_tools::proc
{

namespace
{

// Order-independent identity of a face: its sorted node ids, padded with -1.
using FaceKey = std::array<int64_t, max_face_nodes>;

FaceKey make_key(const std::array<int64_t, max_face_nodes>& nodes, uint8_t num_nodes)
{
    FaceKey key;
    key.fill(-1);
    std::copy_n(nodes.begin(), num_nodes, key.begin());
    std::sort(key.begin(), key.begin() + num_nodes);
    return key;
}

Face make_face(const Mesh64::CellBlock& block, CellRef cell, const LocalFace& local)
{
    const auto nodes = cell_nodes(block, cell.cell);
    Face face;
    face.num_nodes = local.num_nodes;
    face.cell = cell;
    for (uint8_t i = 0; i < local.num_nodes; ++i)
        face.nodes[i] = nodes[local.nodes[i]];
    return face;
}

// Calls fn(block_index, block, cell_index) for every cell of every supported block.
template <typename Fn> void for_each_cell(const Mesh64& mesh, Fn&& fn)
{
    for (uint32_t b = 0; b < mesh.cell_blocks.size(); ++b)
    {
        const auto& block = mesh.cell_blocks[b];
        if (!is_supported(block.element_type))
            continue;
        const size_t n = num_cells(block);
        for (uint64_t c = 0; c < n; ++c)
            fn(b, block, c);
    }
}

} // namespace

void validate_connectivity(const Mesh64& mesh)
{
    const auto n_points = static_cast<int64_t>(num_points(mesh));
    for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
    {
        const auto& block = mesh.cell_blocks[b];
        const size_t n = block.element_type.num_linear_nodes;
        if (n != 0 && block.connectivity.size() % n != 0)
            throw std::runtime_error(std::format("Cell block {} ('{}'): connectivity size {} is not a multiple of {}.",
                                                 b, block.name, block.connectivity.size(), n));
        parallel::for_chunks(
            block.connectivity.size(),
            [&](size_t begin, size_t end, size_t) {
                for (size_t i = begin; i < end; ++i)
                {
                    const int64_t id = block.connectivity[i];
                    if (id < 0 || id >= n_points)
                        throw std::runtime_error(std::format("Cell block {} ('{}'): node id {} out of range [0, {}).",
                                                             b, block.name, id, n_points));
                }
            },
            1 << 16);
    }
}

// =============================================================================
// Shared building blocks
// =============================================================================

namespace
{

// Global numbering of "one entity per (cell, local index)" over all supported
// blocks, e.g. all faces of all cells: entity i belongs to the block whose range
// contains i, cell = (i - first) / per_cell, local = (i - first) % per_cell.
struct EntityLayout
{
    struct Range
    {
        uint32_t block;
        size_t first;
        size_t per_cell;
        size_t cells;
    };
    std::vector<Range> ranges;
    size_t total = 0;

    // `per_cell(block)` = entities per cell of a block (0: skip the block).
    template <typename PerCell> EntityLayout(const Mesh64& mesh, PerCell&& per_cell)
    {
        for (uint32_t b = 0; b < mesh.cell_blocks.size(); ++b)
        {
            const auto& block = mesh.cell_blocks[b];
            if (!is_supported(block.element_type))
                continue;
            const size_t k = per_cell(block);
            const size_t n = num_cells(block);
            if (k == 0 || n == 0)
                continue;
            ranges.push_back({b, total, k, n});
            total += k * n;
        }
    }

    struct Entity
    {
        uint32_t block;
        uint64_t cell;
        uint32_t local;
    };
    Entity decode(size_t i) const
    {
        // Few blocks: a linear scan beats a binary search.
        size_t r = 0;
        while (r + 1 < ranges.size() && ranges[r + 1].first <= i)
            ++r;
        const size_t off = i - ranges[r].first;
        return {ranges[r].block, off / ranges[r].per_cell, static_cast<uint32_t>(off % ranges[r].per_cell)};
    }
};

// Groups items by a node id ("bucket", e.g. the smallest node of a face) with a
// parallel counting sort. Returns bucket offsets (size num_nodes + 1) and the
// item ids ordered by bucket, ascending within each bucket (deterministic).
struct Buckets
{
    std::vector<uint32_t> offsets;
    std::vector<uint32_t> items;
};

template <typename BucketOf> Buckets bucket_by_node(size_t num_items, size_t num_nodes, BucketOf&& bucket_of)
{
    if (num_items > std::numeric_limits<uint32_t>::max())
        throw std::runtime_error("Mesh too large: more than 2^32 faces / edges.");
    Buckets b;
    b.offsets.assign(num_nodes + 1, 0);
    std::vector<uint32_t> key(num_items);
    parallel::for_each_index(num_items, [&](size_t i) {
        key[i] = static_cast<uint32_t>(bucket_of(i));
        std::atomic_ref<uint32_t>(b.offsets[key[i] + 1]).fetch_add(1, std::memory_order_relaxed);
    });
    for (size_t n = 0; n < num_nodes; ++n)
        b.offsets[n + 1] += b.offsets[n];

    // Serial scatter keeps items ascending within a bucket (it is a cheap, linear pass).
    std::vector<uint32_t> cursor(b.offsets.begin(), b.offsets.end() - 1);
    b.items.resize(num_items);
    for (size_t i = 0; i < num_items; ++i)
        b.items[cursor[key[i]]++] = static_cast<uint32_t>(i);
    return b;
}

// Writes the selected items (flag != 0) in index order: out[k] = make(i) for the k-th selected i.
template <typename T, typename Make> std::vector<T> compact(const std::vector<uint8_t>& selected, Make&& make)
{
    const size_t n = selected.size();
    const size_t chunks_max = parallel::thread_count();
    std::vector<size_t> counts(chunks_max + 1, 0);
    // Pass 1: count per chunk; pass 2: write at the chunk's offset.
    const size_t chunks = parallel::for_chunks(n, [&](size_t begin, size_t end, size_t c) {
        size_t k = 0;
        for (size_t i = begin; i < end; ++i)
            k += selected[i] != 0;
        counts[c + 1] = k;
    });
    for (size_t c = 0; c < chunks; ++c)
        counts[c + 1] += counts[c];
    std::vector<T> out(counts[chunks]);
    parallel::for_chunks(n, [&](size_t begin, size_t end, size_t c) {
        size_t k = counts[c];
        for (size_t i = begin; i < end; ++i)
            if (selected[i])
                out[k++] = make(i);
    });
    return out;
}

} // namespace

// =============================================================================
// Faces
// =============================================================================

// Boundary faces in O(n): every face candidate goes into the bucket of its
// smallest node, so identical faces meet in one small bucket; buckets are
// processed in parallel. The result keeps the candidate order, i.e. cell order.
std::vector<Face> extract_boundary_faces(const Mesh64& mesh)
{
    const EntityLayout layout(mesh, [](const Mesh64::CellBlock& block) {
        return block.element_type.dim >= 2 ? element_faces(block.element_type).size() : size_t(0);
    });
    auto face_of = [&](size_t i) {
        const auto e = layout.decode(i);
        const auto& block = mesh.cell_blocks[e.block];
        return make_face(block, {e.block, e.cell}, element_faces(block.element_type)[e.local]);
    };
    auto dim_of = [&](size_t i) { return mesh.cell_blocks[layout.decode(i).block].element_type.dim; };

    const Buckets buckets = bucket_by_node(layout.total, num_points(mesh), [&](size_t i) {
        const Face f = face_of(i);
        return *std::min_element(f.nodes.begin(), f.nodes.begin() + f.num_nodes);
    });

    std::vector<uint8_t> selected(layout.total, 0);
    parallel::for_chunks(
        num_points(mesh),
        [&](size_t node_begin, size_t node_end, size_t) {
            std::vector<std::pair<FaceKey, uint32_t>> group;
            for (size_t node = node_begin; node < node_end; ++node)
            {
                const uint32_t first = buckets.offsets[node], last = buckets.offsets[node + 1];
                if (first == last)
                    continue;
                group.clear();
                for (uint32_t k = first; k < last; ++k)
                {
                    const uint32_t i = buckets.items[k];
                    const Face f = face_of(i);
                    group.emplace_back(make_key(f.nodes, f.num_nodes), i);
                }
                std::sort(group.begin(), group.end()); // by key, then candidate (= cell) order
                for (size_t a = 0; a < group.size();)
                {
                    size_t b = a;
                    size_t count_3d = 0;
                    int64_t first_2d = -1;
                    for (; b < group.size() && group[b].first == group[a].first; ++b)
                    {
                        if (dim_of(group[b].second) == 3)
                            ++count_3d;
                        else if (first_2d < 0)
                            first_2d = group[b].second;
                    }
                    if (first_2d >= 0)
                        selected[first_2d] = 1; // surface cell wins over coincident volume faces
                    else if (count_3d == 1)
                        selected[group[a].second] = 1; // unshared volume face -> boundary
                    a = b;
                }
            }
        },
        1024);

    return compact<Face>(selected, face_of);
}

std::vector<Face> extract_cell_faces(const Mesh64& mesh)
{
    const EntityLayout layout(mesh, [](const Mesh64::CellBlock& block) {
        return block.element_type.dim >= 2 ? element_faces(block.element_type).size() : size_t(0);
    });
    std::vector<Face> result(layout.total);
    parallel::for_each_index(layout.total, [&](size_t i) {
        const auto e = layout.decode(i);
        const auto& block = mesh.cell_blocks[e.block];
        result[i] = make_face(block, {e.block, e.cell}, element_faces(block.element_type)[e.local]);
    });
    return result;
}

// =============================================================================
// Edges
// =============================================================================

std::vector<Edge> extract_unique_edges(const Mesh64& mesh, std::span<const Face> faces)
{
    // All edge candidates: face edges (in face order), then 1D cells.
    std::vector<size_t> face_first(faces.size() + 1, 0);
    for (size_t f = 0; f < faces.size(); ++f)
        face_first[f + 1] = face_first[f] + faces[f].num_nodes;
    const EntityLayout lines(
        mesh, [](const Mesh64::CellBlock& block) { return block.element_type.dim == 1 ? size_t(1) : size_t(0); });
    std::vector<Edge> all(face_first.back() + lines.total);
    parallel::for_each_index(faces.size(), [&](size_t f) {
        const Face& face = faces[f];
        for (uint8_t i = 0; i < face.num_nodes; ++i)
            all[face_first[f] + i] = {{face.nodes[i], face.nodes[(i + 1) % face.num_nodes]}, face.cell};
    });
    parallel::for_each_index(lines.total, [&](size_t i) {
        const auto e = lines.decode(i);
        const auto nodes = cell_nodes(mesh.cell_blocks[e.block], e.cell);
        all[face_first.back() + i] = {{nodes[0], nodes[1]}, {e.block, e.cell}};
    });

    // Bucket by the smaller node; in a bucket the first occurrence of each edge wins.
    const Buckets buckets = bucket_by_node(all.size(), num_points(mesh),
                                           [&](size_t i) { return std::min(all[i].nodes[0], all[i].nodes[1]); });
    std::vector<uint8_t> selected(all.size(), 0);
    parallel::for_chunks(
        num_points(mesh),
        [&](size_t node_begin, size_t node_end, size_t) {
            std::vector<std::pair<int64_t, uint32_t>> group; // (other node, candidate)
            for (size_t node = node_begin; node < node_end; ++node)
            {
                const uint32_t first = buckets.offsets[node], last = buckets.offsets[node + 1];
                group.clear();
                for (uint32_t k = first; k < last; ++k)
                {
                    const uint32_t i = buckets.items[k];
                    group.emplace_back(std::max(all[i].nodes[0], all[i].nodes[1]), i);
                }
                std::sort(group.begin(), group.end());
                for (size_t a = 0; a < group.size(); ++a)
                    if (a == 0 || group[a].first != group[a - 1].first)
                        selected[group[a].second] = 1;
            }
        },
        1024);
    return compact<Edge>(selected, [&](size_t i) { return all[i]; });
}

std::vector<Edge> extract_cell_edges(const Mesh64& mesh)
{
    const EntityLayout layout(mesh,
                              [](const Mesh64::CellBlock& block) { return element_edges(block.element_type).size(); });
    std::vector<Edge> result(layout.total);
    parallel::for_each_index(layout.total, [&](size_t i) {
        const auto e = layout.decode(i);
        const auto& block = mesh.cell_blocks[e.block];
        const auto nodes = cell_nodes(block, e.cell);
        const auto& local = element_edges(block.element_type)[e.local];
        result[i] = {{nodes[local.nodes[0]], nodes[local.nodes[1]]}, {e.block, e.cell}};
    });
    return result;
}

// =============================================================================
// Nodes
// =============================================================================

std::vector<Node> extract_unique_nodes(const Mesh64& mesh, std::span<const Face> faces, std::span<const Edge> edges)
{
    std::vector<uint8_t> seen(num_points(mesh), 0);
    std::vector<Node> result;
    auto add = [&](int64_t node, CellRef cell) {
        if (!seen[node])
        {
            seen[node] = 1;
            result.push_back({node, cell});
        }
    };

    for (const auto& face : faces)
        for (int64_t n : face.loop())
            add(n, face.cell);
    for (const auto& edge : edges)
    {
        add(edge.nodes[0], edge.cell);
        add(edge.nodes[1], edge.cell);
    }
    for_each_cell(mesh, [&](uint32_t b, const Mesh64::CellBlock& block, uint64_t c) {
        if (block.element_type.dim == 0)
            add(cell_nodes(block, c)[0], {b, c});
    });
    return result;
}

std::vector<Node> extract_cell_nodes(const Mesh64& mesh)
{
    const EntityLayout layout(
        mesh, [](const Mesh64::CellBlock& block) { return static_cast<size_t>(block.element_type.num_linear_nodes); });
    std::vector<Node> result(layout.total);
    parallel::for_each_index(layout.total, [&](size_t i) {
        const auto e = layout.decode(i);
        result[i] = {cell_nodes(mesh.cell_blocks[e.block], e.cell)[e.local], {e.block, e.cell}};
    });
    return result;
}

// =============================================================================
// Convenience
// =============================================================================

VisibleTopology extract_visible_topology(const Mesh64& mesh, TopologyMode mode)
{
    validate_connectivity(mesh);

    VisibleTopology topo;
    if (mode == TopologyMode::Boundary)
    {
        topo.faces = extract_boundary_faces(mesh);
        topo.edges = extract_unique_edges(mesh, topo.faces);
        topo.nodes = extract_unique_nodes(mesh, topo.faces, topo.edges);
    }
    else
    {
        topo.faces = extract_cell_faces(mesh);
        topo.edges = extract_cell_edges(mesh);
        topo.nodes = extract_cell_nodes(mesh);
    }
    return topo;
}

} // namespace mesh_tools::proc

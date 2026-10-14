#include "extraction.hpp"

#include <algorithm>
#include <format>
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

// A candidate face, stored compactly as (cell, local face) instead of node ids.
struct FaceCandidate
{
    FaceKey key;
    CellRef cell;
    uint8_t local_face = 0;
    uint8_t cell_dim = 0;
};

bool cell_order_less(const FaceCandidate& a, const FaceCandidate& b)
{
    return std::tie(a.cell.block, a.cell.cell, a.local_face) < std::tie(b.cell.block, b.cell.cell, b.local_face);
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
        for (int64_t id : block.connectivity)
        {
            if (id < 0 || id >= n_points)
                throw std::runtime_error(
                    std::format("Cell block {} ('{}'): node id {} out of range [0, {}).", b, block.name, id, n_points));
        }
    }
}

// =============================================================================
// Faces
// =============================================================================

std::vector<Face> extract_boundary_faces(const Mesh64& mesh)
{
    std::vector<FaceCandidate> candidates;
    for_each_cell(mesh, [&](uint32_t b, const Mesh64::CellBlock& block, uint64_t c) {
        const uint8_t dim = block.element_type.dim;
        if (dim < 2)
            return;
        const auto faces = element_faces(block.element_type);
        for (uint8_t f = 0; f < faces.size(); ++f)
        {
            const Face face = make_face(block, {b, c}, faces[f]);
            candidates.push_back({make_key(face.nodes, face.num_nodes), {b, c}, f, dim});
        }
    });

    // Group identical faces next to each other.
    std::sort(candidates.begin(), candidates.end(), [](const FaceCandidate& a, const FaceCandidate& b) {
        if (a.key != b.key)
            return a.key < b.key;
        return cell_order_less(a, b);
    });

    std::vector<FaceCandidate> selected;
    for (size_t i = 0; i < candidates.size();)
    {
        size_t j = i;
        size_t count_3d = 0;
        const FaceCandidate* first_2d = nullptr;
        for (; j < candidates.size() && candidates[j].key == candidates[i].key; ++j)
        {
            if (candidates[j].cell_dim == 3)
                ++count_3d;
            else if (!first_2d)
                first_2d = &candidates[j];
        }

        if (first_2d)
            selected.push_back(*first_2d); // surface cell wins over coincident volume faces
        else if (count_3d == 1)
            selected.push_back(candidates[i]); // unshared volume face -> boundary
        i = j;
    }

    // Restore cell order (better locality, deterministic output).
    std::sort(selected.begin(), selected.end(), cell_order_less);

    std::vector<Face> result;
    result.reserve(selected.size());
    for (const auto& s : selected)
    {
        const auto& block = mesh.cell_blocks[s.cell.block];
        result.push_back(make_face(block, s.cell, element_faces(block.element_type)[s.local_face]));
    }
    return result;
}

std::vector<Face> extract_cell_faces(const Mesh64& mesh)
{
    std::vector<Face> result;
    for_each_cell(mesh, [&](uint32_t b, const Mesh64::CellBlock& block, uint64_t c) {
        if (block.element_type.dim < 2)
            return;
        for (const auto& local : element_faces(block.element_type))
            result.push_back(make_face(block, {b, c}, local));
    });
    return result;
}

// =============================================================================
// Edges
// =============================================================================

std::vector<Edge> extract_unique_edges(const Mesh64& mesh, std::span<const Face> faces)
{
    std::vector<Edge> all;
    for (const auto& face : faces)
    {
        for (uint8_t i = 0; i < face.num_nodes; ++i)
            all.push_back({{face.nodes[i], face.nodes[(i + 1) % face.num_nodes]}, face.cell});
    }
    for_each_cell(mesh, [&](uint32_t b, const Mesh64::CellBlock& block, uint64_t c) {
        if (block.element_type.dim != 1)
            return;
        const auto nodes = cell_nodes(block, c);
        all.push_back({{nodes[0], nodes[1]}, {b, c}});
    });

    // Sort (key, original position) so the first occurrence of each edge wins.
    struct Entry
    {
        int64_t lo, hi;
        size_t index;
    };
    std::vector<Entry> entries;
    entries.reserve(all.size());
    for (size_t i = 0; i < all.size(); ++i)
    {
        const auto [a, b] = all[i].nodes;
        entries.push_back({std::min(a, b), std::max(a, b), i});
    }
    std::sort(entries.begin(), entries.end(), [](const Entry& x, const Entry& y) {
        return std::tie(x.lo, x.hi, x.index) < std::tie(y.lo, y.hi, y.index);
    });

    std::vector<size_t> keep;
    for (size_t i = 0; i < entries.size(); ++i)
    {
        if (i == 0 || entries[i].lo != entries[i - 1].lo || entries[i].hi != entries[i - 1].hi)
            keep.push_back(entries[i].index);
    }
    std::sort(keep.begin(), keep.end());

    std::vector<Edge> result;
    result.reserve(keep.size());
    for (size_t i : keep)
        result.push_back(all[i]);
    return result;
}

std::vector<Edge> extract_cell_edges(const Mesh64& mesh)
{
    std::vector<Edge> result;
    for_each_cell(mesh, [&](uint32_t b, const Mesh64::CellBlock& block, uint64_t c) {
        const auto nodes = cell_nodes(block, c);
        for (const auto& e : element_edges(block.element_type))
            result.push_back({{nodes[e.nodes[0]], nodes[e.nodes[1]]}, {b, c}});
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
    std::vector<Node> result;
    for_each_cell(mesh, [&](uint32_t b, const Mesh64::CellBlock& block, uint64_t c) {
        for (int64_t n : cell_nodes(block, c))
            result.push_back({n, {b, c}});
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

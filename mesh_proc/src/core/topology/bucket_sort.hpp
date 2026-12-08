#pragma once

// Internal helpers of the topology code: parallel grouping of items by a node id.
#include "core/mesh_types.hpp"
#include "element_topology.hpp"
#include "parallel/parallel.hpp"

#include <atomic>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

namespace mesh_tools::proc::detail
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
            {
                continue;
            }
            const size_t k = per_cell(block);
            const size_t n = num_cells(block);
            if (k == 0 || n == 0)
            {
                continue;
            }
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
        {
            ++r;
        }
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
    {
        throw std::runtime_error("Mesh too large: more than 2^32 faces / edges.");
    }
    Buckets b;
    b.offsets.assign(num_nodes + 1, 0);
    std::vector<uint32_t> key(num_items);
    parallel::for_each_index(num_items, [&](size_t i) {
        key[i] = static_cast<uint32_t>(bucket_of(i));
        std::atomic_ref<uint32_t>(b.offsets[key[i] + 1]).fetch_add(1, std::memory_order_relaxed);
    });
    for (size_t n = 0; n < num_nodes; ++n)
    {
        b.offsets[n + 1] += b.offsets[n];
    }

    // Serial scatter keeps items ascending within a bucket (it is a cheap, linear pass).
    std::vector<uint32_t> cursor(b.offsets.begin(), b.offsets.end() - 1);
    b.items.resize(num_items);
    for (size_t i = 0; i < num_items; ++i)
    {
        b.items[cursor[key[i]]++] = static_cast<uint32_t>(i);
    }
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
        {
            k += selected[i] != 0;
        }
        counts[c + 1] = k;
    });
    for (size_t c = 0; c < chunks; ++c)
    {
        counts[c + 1] += counts[c];
    }
    std::vector<T> out(counts[chunks]);
    parallel::for_chunks(n, [&](size_t begin, size_t end, size_t c) {
        size_t k = counts[c];
        for (size_t i = begin; i < end; ++i)
        {
            if (selected[i])
            {
                out[k++] = make(i);
            }
        }
    });
    return out;
}

} // namespace mesh_tools::proc::detail

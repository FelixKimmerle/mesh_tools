#include "bvh.hpp"

#include "parallel/parallel.hpp"

#include <algorithm>
#include <future>
#include <map>
#include <numeric>

namespace mesh_tools::proc::spatial
{

namespace
{
// Stack size of closest_hit() limits the depth; median splits need ~log2(n / leaf) levels.
constexpr int max_depth = 60;

bool is_leaf(uint32_t count, int depth)
{
    return count <= Bvh::max_leaf_size || depth >= max_depth;
}

uint32_t subtree_size(uint32_t count, int depth, std::map<std::pair<uint32_t, int>, uint32_t>& memo)
{
    if (is_leaf(count, depth))
    {
        return 1;
    }
    if (const auto it = memo.find({count, depth}); it != memo.end())
    {
        return it->second;
    }
    const uint32_t left = count / 2;
    const uint32_t size = 1 + subtree_size(left, depth + 1, memo) + subtree_size(count - left, depth + 1, memo);
    memo[{count, depth}] = size;
    return size;
}

// Nodes in the subtree over `count` primitives (median split: depends on the count only).
// Each level has at most two distinct counts, so the memo keeps this O(log n).
uint32_t subtree_size(uint32_t count, int depth)
{
    std::map<std::pair<uint32_t, int>, uint32_t> memo;
    return subtree_size(count, depth, memo);
}
} // namespace

struct Bvh::BuildContext
{
    std::span<const Aabb> boxes;
    std::vector<Eigen::Vector3f> centers;
    int parallel_depth = 0; // spawn tasks for subtrees above this depth
};

Bvh::Bvh(std::span<const Aabb> boxes)
{
    if (boxes.empty())
    {
        return;
    }
    BuildContext ctx;
    ctx.boxes = boxes;
    m_primitives.resize(boxes.size());
    std::iota(m_primitives.begin(), m_primitives.end(), 0u);
    ctx.centers.resize(boxes.size());
    parallel::for_each_index(boxes.size(), [&](size_t i) { ctx.centers[i] = boxes[i].center(); });

    // 2^parallel_depth subtrees run concurrently: enough to keep all threads busy.
    while ((1u << ctx.parallel_depth) < 2 * parallel::thread_count() && ctx.parallel_depth < 8)
    {
        ++ctx.parallel_depth;
    }

    m_nodes.resize(subtree_size(static_cast<uint32_t>(boxes.size()), 0));
    build(ctx, 0, 1, 0, static_cast<uint32_t>(boxes.size()), 0);
}

// Builds the subtree rooted at `node` over primitive slots [begin, end). Its
// descendants occupy the node slots starting at `free_slot`: the two children
// first, then the left child's descendants, then the right child's.
void Bvh::build(BuildContext& ctx, uint32_t node_index, uint32_t free_slot, uint32_t begin, uint32_t end, int depth)
{
    const uint32_t count = end - begin;
    Aabb box, center_box;
    for (uint32_t i = begin; i < end; ++i)
    {
        box.extend(ctx.boxes[m_primitives[i]]);
        center_box.extend(ctx.centers[m_primitives[i]]);
    }
    Node& node = m_nodes[node_index];
    node.box = box;

    if (is_leaf(count, depth))
    {
        node.first = begin;
        node.count = count;
        return;
    }

    // Median split along the longest axis of the primitive centers.
    const int axis = center_box.longest_axis();
    const uint32_t mid = begin + count / 2;
    std::nth_element(m_primitives.begin() + begin, m_primitives.begin() + mid, m_primitives.begin() + end,
                     [&](uint32_t a, uint32_t b) { return ctx.centers[a][axis] < ctx.centers[b][axis]; });

    const uint32_t left = free_slot, right = free_slot + 1;
    node.first = left;
    node.count = 0;
    const uint32_t left_free = free_slot + 2;
    const uint32_t right_free = left_free + subtree_size(mid - begin, depth + 1) - 1;

    if (depth < ctx.parallel_depth && count > 4096)
    {
        auto task = std::async(std::launch::async, [&] { build(ctx, left, left_free, begin, mid, depth + 1); });
        build(ctx, right, right_free, mid, end, depth + 1);
        task.get();
    }
    else
    {
        build(ctx, left, left_free, begin, mid, depth + 1);
        build(ctx, right, right_free, mid, end, depth + 1);
    }
}

} // namespace mesh_tools::proc::spatial

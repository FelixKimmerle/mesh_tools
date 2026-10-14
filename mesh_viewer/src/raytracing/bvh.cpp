#include "bvh.hpp"

#include <algorithm>
#include <numeric>

namespace mesh_tools::viewer::raytracing
{

namespace
{
// Stack size of closest_hit() limits the depth; median splits need ~log2(n / leaf) levels.
constexpr int max_depth = 60;
} // namespace

Bvh::Bvh(std::span<const Aabb> boxes)
{
    if (boxes.empty())
        return;
    m_primitives.resize(boxes.size());
    std::iota(m_primitives.begin(), m_primitives.end(), 0u);

    std::vector<Eigen::Vector3f> centers(boxes.size());
    for (size_t i = 0; i < boxes.size(); ++i)
        centers[i] = boxes[i].center();

    m_nodes.reserve(2 * boxes.size() / max_leaf_size + 1);
    m_nodes.emplace_back();
    build(0, 0, static_cast<uint32_t>(boxes.size()), boxes, centers, 0);
}

void Bvh::build(uint32_t node_index, uint32_t begin, uint32_t end, std::span<const Aabb> boxes,
                std::vector<Eigen::Vector3f>& centers, int depth)
{
    Aabb box, center_box;
    for (uint32_t i = begin; i < end; ++i)
    {
        box.extend(boxes[m_primitives[i]]);
        center_box.extend(centers[m_primitives[i]]);
    }
    m_nodes[node_index].box = box;

    const uint32_t count = end - begin;
    if (count <= max_leaf_size || depth >= max_depth)
    {
        m_nodes[node_index].first = begin;
        m_nodes[node_index].count = count;
        return;
    }

    // Median split along the longest axis of the primitive centers.
    const int axis = center_box.longest_axis();
    const uint32_t mid = begin + count / 2;
    std::nth_element(m_primitives.begin() + begin, m_primitives.begin() + mid, m_primitives.begin() + end,
                     [&](uint32_t a, uint32_t b) { return centers[a][axis] < centers[b][axis]; });

    const uint32_t left = static_cast<uint32_t>(m_nodes.size());
    m_nodes.emplace_back();
    m_nodes.emplace_back();
    m_nodes[node_index].first = left; // node references are invalidated by emplace_back: index again
    m_nodes[node_index].count = 0;
    build(left, begin, mid, boxes, centers, depth + 1);
    build(left + 1, mid, end, boxes, centers, depth + 1);
}

} // namespace mesh_tools::viewer::raytracing

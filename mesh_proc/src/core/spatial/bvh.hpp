#pragma once

#include "ray.hpp"

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace mesh_tools::proc::spatial
{

// Bounding volume hierarchy over arbitrary primitives, given only their boxes.
//
// The BVH knows nothing about the primitives themselves: closest_hit() asks a
// callback to intersect a primitive, which keeps it usable for triangles,
// lines, points, other BVHs (a two-level scene BVH), ...
//
// Build: top-down, split at the median of the primitive centers along the
// longest axis. Because median splits make the tree shape depend only on the
// primitive counts, every subtree's node range is known in advance, so the
// subtrees are built in parallel into one preallocated node array (same
// result as a serial build). Swap in SAH binning for faster traversal.
class Bvh
{
  public:
    struct Node
    {
        Aabb box;
        uint32_t first = 0; // inner node: index of the left child (right = left + 1); leaf: first primitive slot
        uint32_t count = 0; // number of primitives (0 for inner nodes)
    };

    static constexpr uint32_t max_leaf_size = 4;

    Bvh() = default;
    explicit Bvh(std::span<const Aabb> primitive_boxes);

    bool empty() const
    {
        return m_nodes.empty();
    }
    const std::vector<Node>& nodes() const
    {
        return m_nodes;
    }
    // Primitive ids in leaf order (leaves reference ranges of this array).
    const std::vector<uint32_t>& primitives() const
    {
        return m_primitives;
    }

    struct Hit
    {
        uint32_t primitive = 0;
        float t = 0.0f;
    };

    // Closest intersection along the ray. `test(primitive, ray)` returns the hit
    // distance t (within [ray.t_min, ray.t_max]) or nullopt.
    template <typename PrimitiveTest> std::optional<Hit> closest_hit(Ray ray, PrimitiveTest&& test) const
    {
        if (m_nodes.empty())
        {
            return std::nullopt;
        }
        const Eigen::Vector3f inv_dir = ray.direction.cwiseInverse();
        std::optional<Hit> best;

        uint32_t stack[64];
        uint32_t size = 0;
        stack[size++] = 0;
        while (size > 0)
        {
            const Node& node = m_nodes[stack[--size]];
            if (!intersect(node.box, ray, inv_dir))
            {
                continue;
            }
            if (node.count > 0)
            {
                for (uint32_t i = node.first; i < node.first + node.count; ++i)
                {
                    if (const std::optional<float> t = test(m_primitives[i], ray))
                    {
                        best = Hit{m_primitives[i], *t};
                        ray.t_max = *t; // only closer hits from now on
                    }
                }
            }
            else
            {
                // Visit the nearer child first so t_max shrinks early.
                const uint32_t left = node.first, right = node.first + 1;
                const auto tl = intersect(m_nodes[left].box, ray, inv_dir);
                const auto tr = intersect(m_nodes[right].box, ray, inv_dir);
                if (tl && tr)
                {
                    const bool left_first = *tl <= *tr;
                    stack[size++] = left_first ? right : left;
                    stack[size++] = left_first ? left : right;
                }
                else if (tl)
                {
                    stack[size++] = left;
                }
                else if (tr)
                {
                    stack[size++] = right;
                }
            }
        }
        return best;
    }

    // Visits every primitive whose box overlaps `box` (e.g. all primitives near a
    // point). `visit(primitive)` returns false to stop early. Returns false if stopped.
    template <typename Visitor> bool query(const Aabb& box, Visitor&& visit) const
    {
        if (m_nodes.empty())
        {
            return true;
        }
        uint32_t stack[64];
        uint32_t size = 0;
        stack[size++] = 0;
        while (size > 0)
        {
            const Node& node = m_nodes[stack[--size]];
            if (!overlaps(node.box, box))
            {
                continue;
            }
            if (node.count > 0)
            {
                for (uint32_t i = node.first; i < node.first + node.count; ++i)
                {
                    if (!visit(m_primitives[i]))
                    {
                        return false;
                    }
                }
            }
            else
            {
                stack[size++] = node.first + 1;
                stack[size++] = node.first;
            }
        }
        return true;
    }

  private:
    struct BuildContext;
    void build(BuildContext& ctx, uint32_t node, uint32_t free_slot, uint32_t begin, uint32_t end, int depth);

    std::vector<Node> m_nodes;
    std::vector<uint32_t> m_primitives;
};

} // namespace mesh_tools::proc::spatial

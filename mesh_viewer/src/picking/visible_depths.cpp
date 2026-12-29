#include "visible_depths.hpp"

#include <algorithm>
#include <cstddef>
#include <utility>
#include <vector>

namespace mesh_tools::viewer
{

std::optional<DepthRange> visible_depths(const Frustum& view, std::span<const DrawItem> items, float shrink)
{
    constexpr int columns = 20, rows = 13;
    std::vector<std::pair<const DrawItem*, Eigen::Matrix4f>> targets;
    for (const DrawItem& item : items)
    {
        if (item.faces)
        {
            targets.emplace_back(&item, item.model.inverse().cast<float>());
        }
    }
    std::vector<float> depths;
    for (int i = 0; i < columns * rows && !targets.empty(); ++i)
    {
        const Eigen::Vector2f at(2.0f * (float(i % columns) + 0.5f) / float(columns) - 1.0f,
                                 2.0f * (float(i / columns) + 0.5f) / float(rows) - 1.0f);
        proc::spatial::Ray ray;
        ray.origin = view.eye.cast<float>();
        ray.direction = view.ray_direction(at); // (its parameter is the depth)
        ray.t_min = view.z_near;
        ray.t_max = view.z_far;
        std::optional<float> depth;
        for (const auto& [item, to_model] : targets)
        {
            proc::spatial::Ray local = ray.transformed(to_model);
            local.t_max = depth.value_or(view.z_far);
            if (const auto hit = item->faces->closest_hit(local, shrink, item->visible_blocks))
            {
                depth = hit->t;
            }
        }
        if (depth)
        {
            depths.push_back(*depth);
        }
    }
    if (depths.empty())
    {
        return std::nullopt;
    }
    std::sort(depths.begin(), depths.end());
    const size_t few = depths.size() / 50;
    return DepthRange{depths[few], depths[depths.size() - 1 - few]};
}

} // namespace mesh_tools::viewer

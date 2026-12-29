#include "scene_probe.hpp"

#include "render/viewport_renderer.hpp"

#include <algorithm>
#include <cmath>

namespace mesh_tools::viewer::headset
{

namespace
{

using Eigen::Vector3d;
using Eigen::Vector3f;

double distance_to_triangle(const Vector3f& p, const Vector3f& a, const Vector3f& b, const Vector3f& c)
{
    const auto to_segment = [&](const Vector3f& u, const Vector3f& v) {
        const Vector3f d = v - u;
        const float t = std::clamp((p - u).dot(d) / std::max(d.squaredNorm(), 1e-30f), 0.0f, 1.0f);
        return (p - u - t * d).norm();
    };
    const Vector3f n = (b - a).cross(c - a);
    const float area = n.norm();
    if (area > 1e-30f && (b - a).cross(p - a).dot(n) >= 0.0f && (c - b).cross(p - b).dot(n) >= 0.0f &&
        (a - c).cross(p - c).dot(n) >= 0.0f)
    {
        return std::abs((p - a).dot(n)) / area;
    }
    return std::min({to_segment(a, b), to_segment(b, c), to_segment(c, a)});
}

struct Finder
{
    std::span<const DrawItem> items;
    const std::unordered_map<ObjectId, Eigen::Isometry3d>& parts;
    float shrink;
    Vector3d center;
    double radius;

    Eigen::Matrix4f model(const DrawItem& item) const
    {
        const auto it = parts.find(item.object);
        return (it == parts.end() ? item.model : Eigen::Matrix4d(it->second.matrix() * item.model)).cast<float>();
    }

    struct Hit
    {
        const DrawItem* item = nullptr;
        double t = 0.0;
        uint32_t face = 0;
        bool from_behind = false;
    };
    static PartHit found(const DrawItem& item, uint32_t face, const Vector3d& point)
    {
        const proc::CellRef cell = item.faces->face_cell(face);
        return {item.object, point, face, cell.block, cell.cell};
    }
    std::optional<Hit> closest(const Vector3d& origin, const Vector3d& direction) const
    {
        proc::spatial::Ray ray;
        ray.origin = origin.cast<float>();
        ray.direction = direction.cast<float>();
        ray.t_max = static_cast<float>(1e3 * radius + (origin - center).norm());
        std::optional<Hit> best;
        for (const DrawItem& item : items)
        {
            if (!item.faces)
            {
                continue;
            }
            const proc::spatial::Ray local = ray.transformed(model(item).inverse());
            if (const auto hit = item.faces->closest_hit(local, shrink, item.visible_blocks))
            {
                const auto loop = item.faces->face_loop(hit->face, shrink);
                const Vector3f normal = (loop.points[1] - loop.points[0]).cross(loop.points[2] - loop.points[0]);
                ray.t_max = hit->t;
                best = Hit{&item, double(hit->t), hit->face, normal.dot(local.direction) > 0.0f};
            }
        }
        return best;
    }

    // The nearest surface within `reach`, else the solid part that `point` is inside of.
    std::optional<PartHit> touch(const Vector3d& point, double reach) const
    {
        std::optional<PartHit> best;
        double nearest = reach;
        for (const DrawItem& item : items)
        {
            if (!item.faces)
            {
                continue;
            }
            const Eigen::Matrix4f to_scene = model(item);
            const double scale = to_scene.col(0).head<3>().norm();
            const Vector3f p = (to_scene.inverse() * point.cast<float>().homogeneous()).head<3>();
            const Vector3f half = Vector3f::Constant(static_cast<float>(nearest / scale));
            item.faces->query_cells({p - half, p + half}, [&](uint32_t first, uint32_t end) {
                for (uint32_t face = first; face < end; ++face)
                {
                    if (!block_shown(item.visible_blocks, item.faces->face_cell(face).block))
                    {
                        continue;
                    }
                    const FaceGeometry::Loop loop = item.faces->face_loop(face, shrink);
                    for (size_t t = 1; t + 1 < loop.size; ++t)
                    {
                        const double d =
                            scale * distance_to_triangle(p, loop.points[0], loop.points[t], loop.points[t + 1]);
                        if (d < nearest)
                        {
                            nearest = d;
                            best = found(item, face, point);
                        }
                    }
                }
                return nearest > 0.2 * reach; // near enough: no need to look further
            });
        }
        if (best)
        {
            return best;
        }
        const Vector3d any = Vector3d(0.3, 0.5, 0.81).normalized();
        const auto ahead = closest(point, any), behind = closest(point, -any);
        if (ahead && behind && ahead->item == behind->item && ahead->from_behind && behind->from_behind)
        {
            return found(*ahead->item, ahead->face, point);
        }
        return std::nullopt;
    }
};

} // namespace

SceneProbe make_probe(std::span<const DrawItem> items, const std::unordered_map<ObjectId, Eigen::Isometry3d>& parts,
                      float shrink, const Vector3d& center, double radius)
{
    const Finder finder{items, parts, shrink, center, radius};
    SceneProbe out;
    out.center = center;
    out.radius = radius;
    out.ray = [finder](const Vector3d& origin, const Vector3d& direction) -> std::optional<PartHit> {
        const auto hit = finder.closest(origin, direction);
        return hit ? std::optional(Finder::found(*hit->item, hit->face, origin + hit->t * direction)) : std::nullopt;
    };
    out.touch = [finder](const Vector3d& point, double reach) { return finder.touch(point, reach); };
    return out;
}

} // namespace mesh_tools::viewer::headset

#pragma once

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

// Minimal ray tracing building blocks. Independent of meshes and Vulkan, so they
// can be reused for other queries (point location, measurements, a CPU renderer, ...).
namespace mesh_tools::proc::spatial
{

struct Ray
{
    Eigen::Vector3f origin;
    Eigen::Vector3f direction; // need not be normalized; t is in units of |direction|
    float t_min = 0.0f;
    float t_max = std::numeric_limits<float>::infinity();

    Eigen::Vector3f at(float t) const
    {
        return origin + t * direction;
    }

    // Ray in another frame: `transform` maps points from the current frame into the new one.
    Ray transformed(const Eigen::Matrix4f& transform) const
    {
        Ray r = *this;
        r.origin = (transform * origin.homogeneous()).head<3>();
        r.direction = transform.topLeftCorner<3, 3>() * direction; // t stays comparable
        return r;
    }
};

// Axis-aligned box with float bounds.
struct Aabb
{
    Eigen::Vector3f min = Eigen::Vector3f::Constant(std::numeric_limits<float>::infinity());
    Eigen::Vector3f max = Eigen::Vector3f::Constant(-std::numeric_limits<float>::infinity());

    void extend(const Eigen::Vector3f& p)
    {
        min = min.cwiseMin(p);
        max = max.cwiseMax(p);
    }
    void extend(const Aabb& b)
    {
        min = min.cwiseMin(b.min);
        max = max.cwiseMax(b.max);
    }
    Eigen::Vector3f center() const
    {
        return 0.5f * (min + max);
    }
    int longest_axis() const
    {
        const Eigen::Vector3f e = max - min;
        return e.x() > e.y() ? (e.x() > e.z() ? 0 : 2) : (e.y() > e.z() ? 1 : 2);
    }
};

inline bool overlaps(const Aabb& a, const Aabb& b)
{
    return (a.min.array() <= b.max.array()).all() && (b.min.array() <= a.max.array()).all();
}

// Slab test. `inv_dir` = 1 / ray.direction (precomputed per ray). Returns the entry t or nullopt.
inline std::optional<float> intersect(const Aabb& box, const Ray& ray, const Eigen::Vector3f& inv_dir)
{
    float t0 = ray.t_min, t1 = ray.t_max;
    for (int a = 0; a < 3; ++a)
    {
        float near_t = (box.min[a] - ray.origin[a]) * inv_dir[a];
        float far_t = (box.max[a] - ray.origin[a]) * inv_dir[a];
        if (near_t > far_t)
        {
            std::swap(near_t, far_t);
        }
        // NaN (0 * inf for rays parallel to a slab through its border) must not shrink the interval.
        t0 = near_t > t0 ? near_t : t0;
        t1 = far_t < t1 ? far_t : t1;
        if (t0 > t1)
        {
            return std::nullopt;
        }
    }
    return t0;
}

struct TriangleHit
{
    float t = 0.0f;
    float u = 0.0f, v = 0.0f; // barycentric coordinates of vertices 1 and 2
};

// Moeller-Trumbore, two-sided (mesh faces may be seen from both sides).
inline std::optional<TriangleHit> intersect_triangle(const Ray& ray, const Eigen::Vector3f& p0,
                                                     const Eigen::Vector3f& p1, const Eigen::Vector3f& p2)
{
    const Eigen::Vector3f e1 = p1 - p0, e2 = p2 - p0;
    const Eigen::Vector3f pv = ray.direction.cross(e2);
    const float det = e1.dot(pv);
    if (std::abs(det) < 1e-20f)
    {
        return std::nullopt; // parallel or degenerate
    }
    const float inv_det = 1.0f / det;
    const Eigen::Vector3f tv = ray.origin - p0;
    const float u = tv.dot(pv) * inv_det;
    if (u < 0.0f || u > 1.0f)
    {
        return std::nullopt;
    }
    const Eigen::Vector3f qv = tv.cross(e1);
    const float v = ray.direction.dot(qv) * inv_det;
    if (v < 0.0f || u + v > 1.0f)
    {
        return std::nullopt;
    }
    const float t = e2.dot(qv) * inv_det;
    if (t < ray.t_min || t > ray.t_max)
    {
        return std::nullopt;
    }
    return TriangleHit{t, u, v};
}

} // namespace mesh_tools::proc::spatial

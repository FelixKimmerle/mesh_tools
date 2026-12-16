#include "screen_geometry.hpp"

#include <algorithm>
#include <cmath>

namespace mesh_tools::viewer
{

float segment_distance(const Eigen::Vector2f& p, const Eigen::Vector2f& a, const Eigen::Vector2f& b)
{
    const Eigen::Vector2f ab = b - a;
    const float len2 = ab.squaredNorm();
    const float t = len2 > 0.0f ? std::clamp((p - a).dot(ab) / len2, 0.0f, 1.0f) : 0.0f;
    return (a + t * ab - p).norm();
}

Eigen::Vector2f polygon_centroid(std::span<const Eigen::Vector2f> p)
{
    if (p.empty())
    {
        return Eigen::Vector2f::Zero();
    }
    // Relative to the first point: with absolute screen coordinates (hundreds of pixels) the
    // products x * y cancel in float to an error as large as a small polygon's whole area,
    // putting the centroid of a sub-pixel face pixels away from it.
    const Eigen::Vector2f o = p[0];
    float area = 0.0f, extent = 0.0f;
    Eigen::Vector2f c = Eigen::Vector2f::Zero(), mean = Eigen::Vector2f::Zero();
    for (size_t i = 0; i < p.size(); ++i)
    {
        const Eigen::Vector2f a = p[i] - o;
        const Eigen::Vector2f b = p[(i + 1) % p.size()] - o;
        const float cross = a.x() * b.y() - b.x() * a.y();
        area += cross;
        c += (a + b) * cross;
        mean += a;
        extent = std::max(extent, a.cwiseAbs().maxCoeff());
    }
    if (std::abs(area) <= 1e-6f * extent * extent) // degenerate (relative: faces may be sub-pixel)
    {
        return o + mean / float(p.size());
    }
    return o + c / (3.0f * area);
}

bool intersect(const Obb& a, const Obb& b)
{
    const Eigen::Vector2f d = b.center - a.center;
    const Eigen::Vector2f av(-a.axis.y(), a.axis.x()), bv(-b.axis.y(), b.axis.x());
    for (const Eigen::Vector2f& n : {a.axis, av, b.axis, bv})
    {
        const float ra = a.half.x() * std::abs(a.axis.dot(n)) + a.half.y() * std::abs(av.dot(n));
        const float rb = b.half.x() * std::abs(b.axis.dot(n)) + b.half.y() * std::abs(bv.dot(n));
        if (std::abs(d.dot(n)) >= ra + rb)
        {
            return false;
        }
    }
    return true;
}

} // namespace mesh_tools::viewer

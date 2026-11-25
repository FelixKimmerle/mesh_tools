#include "screen_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace mesh_tools::viewer
{

float segment_distance(const Eigen::Vector2f& p, const Eigen::Vector2f& a, const Eigen::Vector2f& b)
{
    const Eigen::Vector2f ab = b - a;
    const float len2 = ab.squaredNorm();
    const float t = len2 > 0.0f ? std::clamp((p - a).dot(ab) / len2, 0.0f, 1.0f) : 0.0f;
    return (a + t * ab - p).norm();
}

// Clips a polygon to the rectangle [0, size] (Sutherland-Hodgman).
std::vector<Eigen::Vector2f> clip_polygon(std::span<const Eigen::Vector2f> polygon, const Eigen::Vector2f& size)
{
    std::vector<Eigen::Vector2f> out(polygon.begin(), polygon.end()), in;
    for (int axis = 0; axis < 2; ++axis)
        for (const float sign : {1.0f, -1.0f})
        {
            // Keep sign * (p[axis] - bound) >= 0 with bound 0 (sign +1) or size (sign -1).
            const float bound = sign > 0.0f ? 0.0f : size[axis];
            in.swap(out);
            out.clear();
            for (size_t i = 0; i < in.size(); ++i)
            {
                const Eigen::Vector2f& a = in[i];
                const Eigen::Vector2f& b = in[(i + 1) % in.size()];
                const float da = sign * (a[axis] - bound), db = sign * (b[axis] - bound);
                if (da >= 0.0f)
                    out.push_back(a);
                if ((da >= 0.0f) != (db >= 0.0f))
                    out.push_back(a + (b - a) * (da / (da - db)));
            }
        }
    return out;
}

Eigen::Vector2f polygon_centroid(std::span<const Eigen::Vector2f> p)
{
    float area = 0.0f;
    Eigen::Vector2f c = Eigen::Vector2f::Zero(), mean = Eigen::Vector2f::Zero();
    for (size_t i = 0; i < p.size(); ++i)
    {
        const Eigen::Vector2f& a = p[i];
        const Eigen::Vector2f& b = p[(i + 1) % p.size()];
        const float cross = a.x() * b.y() - b.x() * a.y();
        area += cross;
        c += (a + b) * cross;
        mean += a;
    }
    if (std::abs(area) < 1e-6f)
        return mean / float(std::max<size_t>(p.size(), 1));
    return c / (3.0f * area);
}

bool inside_polygon(const Eigen::Vector2f& q, std::span<const Eigen::Vector2f> p)
{
    bool inside = false;
    for (size_t i = 0, j = p.size() - 1; i < p.size(); j = i++)
        if ((p[i].y() > q.y()) != (p[j].y() > q.y()) &&
            q.x() < (p[j].x() - p[i].x()) * (q.y() - p[i].y()) / (p[j].y() - p[i].y()) + p[i].x())
            inside = !inside;
    return inside;
}

bool clip_segment(Eigen::Vector2f& a, Eigen::Vector2f& b, const Eigen::Vector2f& size)
{
    float t0 = 0.0f, t1 = 1.0f;
    const Eigen::Vector2f d = b - a;
    for (int axis = 0; axis < 2; ++axis)
        for (const auto [p, q] : {std::pair{-d[axis], a[axis]}, std::pair{d[axis], size[axis] - a[axis]}})
        {
            if (p == 0.0f)
            {
                if (q < 0.0f)
                    return false;
                continue;
            }
            const float r = q / p;
            if (p < 0.0f)
                t0 = std::max(t0, r);
            else
                t1 = std::min(t1, r);
            if (t0 > t1)
                return false;
        }
    const Eigen::Vector2f a0 = a;
    a = a0 + t0 * d;
    b = a0 + t1 * d;
    return true;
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
            return false;
    }
    return true;
}

} // namespace mesh_tools::viewer

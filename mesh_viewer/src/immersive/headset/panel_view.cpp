#include "panel_view.hpp"

#include <algorithm>
#include <cmath>

namespace mesh_tools::viewer::headset
{

using Eigen::Isometry3d;
using Eigen::Vector2d;
using Eigen::Vector2i;
using Eigen::Vector3d;

namespace
{

// Whether a part of the panel may be in the eye's picture.
bool sees(const EyeView& eye, const Isometry3d& pose, const Vector2d& size)
{
    constexpr double nearest = 0.05; // m
    Vector2d lo = Vector2d::Constant(1e9), hi = -lo;
    int in_front = 0;
    for (const Vector2d& corner : {Vector2d(-0.5, -0.5), Vector2d(0.5, -0.5), Vector2d(0.5, 0.5), Vector2d(-0.5, 0.5)})
    {
        const Vector2d at = corner.cwiseProduct(size);
        const Vector3d p = eye.pose.inverse() * (pose * Vector3d(at.x(), at.y(), 0.0));
        if (p.z() < -nearest)
        {
            ++in_front;
            lo = lo.cwiseMin(p.head<2>() / -p.z());
            hi = hi.cwiseMax(p.head<2>() / -p.z());
        }
    }
    const Vector2d center = eye.center.cast<double>(), half = eye.half.cast<double>();
    return in_front > 0 && (in_front < 4 || ((lo - center - half).maxCoeff() < 0.0 && // (else: it reaches behind)
                                             (center - half - hi).maxCoeff() < 0.0));
}

} // namespace

std::optional<PanelView> panel_view(const Isometry3d& pose, const Vector2d& size, const std::array<EyeView, 2>& eyes,
                                    const Vector2i& pixels, const Vector2i& before)
{
    constexpr double least_distance = 0.1; // m, of the eyes from its plane; more than ClipRange::near
    constexpr int border = 2;              // pixels
    if (!sees(eyes[0], pose, size) && !sees(eyes[1], pose, size))
    {
        return std::nullopt;
    }
    double per_meter = 0.0; // pixels of the headset, where the panel is closest
    std::array<Vector3d, 2> at;
    for (size_t e = 0; e < 2; ++e)
    {
        at[e] = pose.inverse() * eyes[e].pose.translation();
        if (at[e].z() < least_distance)
        {
            return std::nullopt;
        }
        const Vector2d closest = at[e].head<2>().cwiseMax(-0.5 * size).cwiseMin(0.5 * size);
        const double distance = (at[e] - Vector3d(closest.x(), closest.y(), 0.0)).norm();
        const Vector2d per_unit = pixels.cast<double>().cwiseQuotient(2.0 * eyes[e].half.cast<double>());
        per_meter = std::max(per_meter, per_unit.maxCoeff() / distance);
    }

    // The headset's software reads between the pixels: some more than it shows keep texts sharp, but with twice as many
    // it would leave some out, which flickers.
    PanelView out;
    const Vector2d shown = per_meter * size;
    out.pixels = before;
    const double most = ((pixels.array() - 2 * border).cast<double>() / shown.array()).minCoeff();
    if (const double share = (before.x() - 2 * border) / shown.x(); share < 1.0 || share > std::min(1.8, most))
    {
        const double wanted = std::min(1.35, most);
        out.pixels = (wanted * shown).array().floor().max(16.0).matrix().cast<int>() + Vector2i::Constant(2 * border);
    }
    const Vector2d inner = (out.pixels.array() - 2 * border).matrix().cast<double>();
    out.pose = pose;
    out.size = size.cwiseProduct(out.pixels.cast<double>()).cwiseQuotient(inner);
    out.pixel_scale = float(inner.x() / shown.x());
    for (size_t e = 0; e < 2; ++e)
    {
        out.eyes[e].pose.linear() = pose.linear();
        out.eyes[e].pose.translation() = eyes[e].pose.translation();
        out.eyes[e].center = (-at[e].head<2>() / at[e].z()).cast<float>();
        out.eyes[e].half = (0.5 * out.size / at[e].z()).cast<float>();
    }
    const auto wide = float(out.pixels.x() - border), high = float(out.pixels.y() - border);
    out.outline = {Eigen::Vector3f(1.0f, 0.0f, -float(border)), Eigen::Vector3f(0.0f, 1.0f, -float(border)),
                   Eigen::Vector3f(-1.0f, 0.0f, wide), Eigen::Vector3f(0.0f, -1.0f, high)};
    return out;
}

} // namespace mesh_tools::viewer::headset

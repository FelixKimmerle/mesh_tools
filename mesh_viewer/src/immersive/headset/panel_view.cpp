#include "panel_view.hpp"

#include <algorithm>
#include <cmath>

namespace mesh_tools::viewer::headset
{

using Eigen::Vector2d;
using Eigen::Vector2i;
using Eigen::Vector3d;

std::optional<PanelView> panel_view(const std::array<Vector3d, 4>& corners, const std::array<EyeView, 2>& eyes,
                                    const Vector2i& pixels)
{
    constexpr double nearest = 0.05; // m
    constexpr int least = 16;        // pixels
    PanelView out;
    for (size_t e = 0; e < 2; ++e)
    {
        const EyeView& eye = eyes[e];
        const Vector2d left_top(eye.center.x() - eye.half.x(), eye.center.y() + eye.half.y());
        const Vector2d per_unit = pixels.cast<double>().cwiseQuotient(2.0 * eye.half.cast<double>());
        std::array<Vector2d, 4> at; // px, y down
        Vector2d lo = Vector2d::Constant(1e9), hi = -lo, middle = Vector2d::Zero();
        for (size_t i = 0; i < 4; ++i)
        {
            const Vector3d p = eye.pose.inverse() * corners[i];
            if (p.z() > -nearest)
            {
                return std::nullopt;
            }
            at[i] = Vector2d(-p.x() / p.z() - left_top.x(), left_top.y() + p.y() / p.z()).cwiseProduct(per_unit);
            lo = lo.cwiseMin(at[i]);
            hi = hi.cwiseMax(at[i]);
            middle += 0.25 * at[i];
        }
        // On the pixels of the whole picture, and one more for the soft edge
        const Vector2i from = (lo.array().floor() - 1.0).max(0.0).min(1e6).matrix().cast<int>();
        const Vector2i to = (hi.array().ceil() + 1.0).max(0.0).min(1e6).matrix().cast<int>().cwiseMin(pixels);
        const Vector2i size = to - from;
        if (size.minCoeff() < least)
        {
            return std::nullopt;
        }
        out.pixels[e] = size;
        out.eyes[e] = eye;
        const Vector2d center = (0.5 * (from + to).cast<double>()).cwiseQuotient(per_unit);
        out.eyes[e].center = Vector2d(left_top.x() + center.x(), left_top.y() - center.y()).cast<float>();
        out.eyes[e].half = (0.5 * size.cast<double>()).cwiseQuotient(per_unit).cast<float>();
        for (size_t i = 0; i < 4; ++i)
        {
            const Vector2d a = at[i] - from.cast<double>(), along = at[(i + 1) % 4] - at[i];
            const Vector2d across = Vector2d(-along.y(), along.x()).stableNormalized();
            const double side = across.dot(middle - at[i]) < 0.0 ? -1.0 : 1.0;
            out.outlines[e][i] = (side * Vector3d(across.x(), across.y(), -across.dot(a))).cast<float>();
        }
    }
    return out;
}

} // namespace mesh_tools::viewer::headset

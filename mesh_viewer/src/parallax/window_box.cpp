#include "window_box.hpp"

#include <algorithm>

namespace mesh_tools::viewer::parallax
{

std::vector<WireVertex> window_box_lines(int cells_across, int cells_deep)
{
    std::vector<WireVertex> out;
    const auto line = [&](const Eigen::Vector3f& a, const Eigen::Vector3f& b) {
        const std::array<float, 3> p{a.x(), a.y(), a.z()}, q{b.x(), b.y(), b.z()};
        out.push_back({p, p, q}); // (the center is the position: nothing shrinks)
        out.push_back({q, q, p});
    };
    for (int i = 0; i <= cells_across; ++i)
    {
        const float t = float(i) / float(cells_across) - 0.5f;
        line({t, -0.5f, -1.0f}, {t, 0.5f, -1.0f}); // back
        line({-0.5f, t, -1.0f}, {0.5f, t, -1.0f});
        for (const float side : {-0.5f, 0.5f})
        {
            line({t, side, 0.0f}, {t, side, -1.0f}); // floor and ceiling
            if (i > 0 && i < cells_across)           // (the corners are drawn)
            {
                line({side, t, 0.0f}, {side, t, -1.0f}); // left and right
            }
        }
    }
    for (int i = 0; i < cells_deep; ++i)
    {
        const float z = -float(i) / float(cells_deep);
        for (const float side : {-0.5f, 0.5f})
        {
            line({-0.5f, side, z}, {0.5f, side, z});
            line({side, -0.5f, z}, {side, 0.5f, z});
        }
    }
    return out;
}

Eigen::Matrix4f window_box_model(const Camera& camera, float aspect)
{
    const float height = camera.view_height() * (camera.window ? camera.window->scale : 1.0f);
    const Eigen::Vector3f center = camera.window_center();
    // The back is behind everything, and in front of the far plane (1.5 scene radii behind its center).
    const float behind = (camera.scene_center - center).dot(camera.forward()) + 1.3f * camera.scene_radius;
    const float depth = std::clamp(behind, 0.05f * height, 4.0f * height);
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
    model.topLeftCorner<3, 3>() =
        camera.orientation.toRotationMatrix() * Eigen::Vector3f(height * aspect, height, depth).asDiagonal();
    model.topRightCorner<3, 1>() = center;
    return model;
}

} // namespace mesh_tools::viewer::parallax

#include "room.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace mesh_tools::viewer::parallax
{

namespace
{
constexpr float to_radians = std::numbers::pi_v<float> / 180.0f;

Eigen::Matrix3f turn(float degrees, const Eigen::Vector3f& axis)
{
    return Eigen::AngleAxisf(degrees * to_radians, axis).toRotationMatrix();
}
} // namespace

Eigen::Matrix3f DisplayPose::rotation() const
{
    return turn(yaw, Eigen::Vector3f::UnitY()) * turn(-pitch, Eigen::Vector3f::UnitX());
}

Eigen::Matrix3f CameraMount::rotation() const
{
    // The camera faces the viewer: right in its image is the viewer's left.
    const Eigen::Matrix3f facing = Eigen::Vector3f(-1.0f, -1.0f, 1.0f).asDiagonal();
    return turn(yaw, Eigen::Vector3f::UnitY()) * turn(-tilt, Eigen::Vector3f::UnitX()) * facing *
           turn(-roll, Eigen::Vector3f::UnitZ());
}

void CameraMount::aim_from_level_eyes(const Eigen::Vector3f& seen)
{
    // straight ahead is where the camera looks at zero tilt and yaw; the roll stays
    CameraMount level = *this;
    level.tilt = level.yaw = 0.0f;
    const Eigen::Vector3f d = level.rotation() * seen; // where it seems to be without tilt and yaw
    // Rotation(yaw, tilt) * d = (0, 0, |d|)
    tilt = -std::atan2(d.y(), std::hypot(d.x(), d.z())) / to_radians;
    yaw = -std::atan2(d.x(), d.z()) / to_radians;
    // The two angles do not commute; corrections make it exact.
    for (int i = 0; i < 40; ++i)
    {
        const Eigen::Vector3f r = rotation() * seen;
        tilt -= std::atan2(r.y(), r.z()) / to_radians;
        yaw -= std::atan2(r.x(), r.z()) / to_radians;
    }
}

Eigen::Vector3f virtual_eye(const Eigen::Vector3f& eye, const ViewRect& main_rect, const WindowEffect& effect)
{
    Eigen::Vector2f side = effect.rest + effect.motion * (eye.head<2>() - effect.rest);
    if (effect.centered_at_rest)
    {
        side += main_rect.center - effect.rest;
    }
    // Stretching the scene's depth by k looks the same as an eye k times closer.
    return {side.x(), side.y(), eye.z() / std::max(effect.relief, 0.05f)};
}

WindowView window_view(const Eigen::Vector3f& eye, const ViewRect& rect)
{
    const float height = std::max(rect.size.y(), 1.0f);
    WindowView w;
    w.eye.head<2>() = (eye.head<2>() - rect.center) / height;
    w.eye.z() = std::max(eye.z() / height, 0.2f);
    // An eye almost in the plane of the display sees next to nothing of the window, and the image
    // would only be stretched beyond recognition: at most 80 degrees off.
    const float limit = 5.7f * w.eye.z(), off = w.eye.head<2>().norm();
    if (off > limit)
    {
        w.eye.head<2>() *= limit / off;
    }
    return w;
}

WindowView main_window_view(const Eigen::Vector3f& virtual_eye, const ViewRect& rect, const WindowEffect& effect)
{
    WindowView w = window_view(virtual_eye, rect);
    w.depth = effect.behind;
    const float rest_z = effect.rest_distance / std::max(rect.size.y(), 1.0f) / std::max(effect.relief, 0.05f);
    w.scale = rest_z / std::max(rest_z + effect.behind, 0.1f * rest_z);
    return w;
}

WindowView neutral_window(const Camera& camera)
{
    WindowView w;
    w.eye = {0.0f, 0.0f, 0.5f / std::tan(0.5f * camera.fov_y)};
    return w;
}

WindowView blend(const WindowView& a, const WindowView& b, float t)
{
    WindowView w;
    w.eye = a.eye + t * (b.eye - a.eye);
    w.depth = a.depth + t * (b.depth - a.depth);
    w.scale = a.scale + t * (b.scale - a.scale);
    return w;
}

Camera camera_for_display(const Camera& main, const ViewRect& main_rect, const DisplayPose& other,
                          const ViewRect& other_rect)
{
    // The window of the main view in the scene gives the scale of the scene in the room.
    const float window_height = main.view_height() * (main.window ? main.window->scale : 1.0f);
    const float scene_per_mm = window_height / std::max(main_rect.size.y(), 1.0f);
    const Eigen::Vector3f from_main =
        other.center + other.rotation() * Eigen::Vector3f(other_rect.center.x(), other_rect.center.y(), 0.0f) -
        Eigen::Vector3f(main_rect.center.x(), main_rect.center.y(), 0.0f);
    Camera c = main;
    c.window.reset();
    c.target = main.window_center() + main.orientation * from_main * scene_per_mm;
    c.orientation = (main.orientation * Eigen::Quaternionf(other.rotation())).normalized();
    // so that a window of scale 1 has the right height
    c.distance = main.distance * (other_rect.size.y() * scene_per_mm) / main.view_height();
    return c;
}

} // namespace mesh_tools::viewer::parallax

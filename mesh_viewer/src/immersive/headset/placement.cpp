#include "placement.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace mesh_tools::viewer::headset
{

Eigen::Matrix4d Placement::model_of(const Eigen::Isometry3d& pose) const
{
    Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
    m.topLeftCorner<3, 3>() = rotation.conjugate().toRotationMatrix() * pose.linear() / scale;
    m.topRightCorner<3, 1>() = to_scene(pose.translation());
    return m;
}

void Placement::move(const Eigen::Vector3d& from, const Eigen::Vector3d& to, const Eigen::Quaterniond& turn,
                     double factor)
{
    position = to + factor * (turn * (position - from));
    rotation = (turn * rotation).normalized();
    scale *= factor;
}

ClipRange clip_range(const Placement& placement, const Eigen::Vector3d& eye, const Eigen::Vector3d& center,
                     double radius)
{
    ClipRange clip;
    const double farthest = (placement.to_room(center) - eye).norm() + 1.2 * radius * placement.scale;
    clip.far = std::max(clip.far, farthest);
    return clip;
}

Eigen::Vector2f resting_gaze(const EyeView& eye, const Eigen::Isometry3d& head)
{
    const double down = std::tan(10.0 * std::numbers::pi / 180.0);
    const Eigen::Vector3d there = eye.pose.inverse() * (head * Eigen::Vector3d(0.0, -down, -1.0));
    if (there.z() > -0.1) // (no head yet)
    {
        return Eigen::Vector2f::Zero();
    }
    return (there.head<2>() / -there.z()).cast<float>();
}

Frustum eye_frustum(const EyeView& eye, const Placement& placement, const ClipRange& clip)
{
    Frustum f;
    f.eye = placement.to_scene(eye.pose.translation());
    f.orientation = (placement.rotation.conjugate() * Eigen::Quaterniond(eye.pose.linear())).normalized().cast<float>();
    f.center = eye.center;
    f.half = eye.half;
    f.z_near = static_cast<float>(clip.near / placement.scale);
    f.z_far = static_cast<float>(clip.far / placement.scale);
    return f;
}

HeadView head_view(const Eigen::Isometry3d& head, const Placement& placement, const ClipRange& clip)
{
    HeadView h;
    h.eye = placement.to_scene(head.translation());
    h.orientation = (placement.rotation.conjugate() * Eigen::Quaterniond(head.linear())).normalized().cast<float>();
    h.z_near = static_cast<float>(clip.near / placement.scale);
    h.z_far = static_cast<float>(clip.far / placement.scale);
    return h;
}

Eigen::Quaterniond upright_as_seen(const Eigen::Quaternionf& camera_orientation)
{
    const Eigen::Quaterniond camera = camera_orientation.cast<double>().normalized();
    const Eigen::Vector3d screen_up = camera * Eigen::Vector3d::UnitY();
    int axis = 2;
    if (std::abs(screen_up.z()) < 0.5)
    {
        axis = std::abs(screen_up.x()) > std::abs(screen_up.y()) ? 0 : 1;
    }
    const Eigen::Vector3d up = Eigen::Vector3d::Unit(axis) * (screen_up[axis] < 0.0 ? -1.0 : 1.0);
    // (never parallel to `up`: that is within 60 degrees of the screen's up)
    const Eigen::Vector3d screen_right = camera * Eigen::Vector3d::UnitX();
    const Eigen::Vector3d right = (screen_right - up * up.dot(screen_right)).normalized();
    Eigen::Matrix3d to_scene;
    to_scene << right, up, right.cross(up);
    return Eigen::Quaterniond(Eigen::Matrix3d(to_scene.transpose())).normalized();
}

Eigen::Quaterniond heading(const Eigen::Isometry3d& head)
{
    Eigen::Vector3d ahead = -head.linear().col(2);
    if (std::hypot(ahead.x(), ahead.z()) < 0.2) // looking straight up or down: where the top of the head points
    {
        ahead = head.linear().col(1) * (ahead.y() < 0.0 ? 1.0 : -1.0);
    }
    return Eigen::Quaterniond(Eigen::AngleAxisd(std::atan2(-ahead.x(), -ahead.z()), Eigen::Vector3d::UnitY()));
}

} // namespace mesh_tools::viewer::headset

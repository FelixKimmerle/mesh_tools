#pragma once

#include "render/camera.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace mesh_tools::viewer::headset
{

// The room: meters, x right, y up from the floor, z back (as OpenXR).

// Where the scene is in the room: room = position + scale * rotation * scene.
struct Placement
{
    Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    double scale = 1.0;

    Eigen::Vector3d to_room(const Eigen::Vector3d& scene) const
    {
        return position + scale * (rotation * scene);
    }
    Eigen::Vector3d to_scene(const Eigen::Vector3d& room) const
    {
        return rotation.conjugate() * (room - position) / scale;
    }
    // The model matrix, in the scene, of something that has the pose `pose` in the room (and is made of meters).
    Eigen::Matrix4d model_of(const Eigen::Isometry3d& pose) const;

    // Turns by `turn` and scales by `factor`, `from` (room) ends up at `to`.
    void move(const Eigen::Vector3d& from, const Eigen::Vector3d& to, const Eigen::Quaterniond& turn,
              double factor = 1.0);
};

// One eye: its pose in the room, and the extent of its picture at depth 1 (as in Frustum).
struct EyeView
{
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    Eigen::Vector2f center = Eigen::Vector2f::Zero();
    Eigen::Vector2f half = Eigen::Vector2f::Ones();
};

// Near and far clip planes (meters) for an eye or head at `eye` that show the scene (a bounding
// sphere, scene units), one's own hands, and the floor around.
struct ClipRange
{
    double near = 0.05;
    double far = 20.0;
};
ClipRange clip_range(const Placement& placement, const Eigen::Vector3d& eye, const Eigen::Vector3d& center,
                     double radius);

// Where an eye looks when nothing in particular calls it: a meter away and a bit down, as a point at depth 1 (x right,
// y up). Both eyes meet there, so near things are in the same part of both pictures. WiVRn sends that place with the
// most pixels (default_foveation_pitch, default_convergence_distance in its headset app).
Eigen::Vector2f resting_gaze(const EyeView& eye, const Eigen::Isometry3d& head);

Frustum eye_frustum(const EyeView& eye, const Placement& placement, const ClipRange& clip);
HeadView head_view(const Eigen::Isometry3d& head, const Placement& placement, const ClipRange& clip);

// The way the scene faces somebody who sees it on the screen like `camera` shows it, but standing
// upright: maps scene axes to theirs (x right, y up, z towards them). The scene axis that is up on the
// screen, z if in doubt, is up.
Eigen::Quaterniond upright_as_seen(const Eigen::Quaternionf& camera_orientation);

// The direction somebody looks, without looking up or down: a turn around y (identity: along -z).
Eigen::Quaterniond heading(const Eigen::Isometry3d& head);

} // namespace mesh_tools::viewer::headset

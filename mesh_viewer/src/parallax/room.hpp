#pragma once

#include "render/camera.hpp"

#include <Eigen/Dense>

namespace mesh_tools::viewer::parallax
{

// Where displays, camera and viewers are. Millimeters, in the frame of the main display as somebody
// in front of it sees it: the origin is the middle of its image, x right, y up, z towards the viewer.

// A display. Its own frame: the same axes, at its own middle.
struct DisplayPose
{
    Eigen::Vector2f size = {597.0f, 336.0f}; // of the image (27 inches)
    Eigen::Vector3f center = Eigen::Vector3f::Zero();
    float yaw = 0.0f;   // degrees, turned to face further right (a display on the left faces the viewer: > 0)
    float pitch = 0.0f; // degrees, turned to face further up

    Eigen::Matrix3f rotation() const; // display -> room
    Eigen::Vector3f to_display(const Eigen::Vector3f& room) const
    {
        return rotation().transpose() * (room - center);
    }

    bool operator==(const DisplayPose&) const = default;
};

// The tracking camera, relative to the middle of the top edge of the main display's image.
struct CameraMount
{
    Eigen::Vector3f offset = {0.0f, 20.0f, 0.0f};
    float tilt = 0.0f; // degrees, looking up
    float yaw = 0.0f;  // degrees, turned to the viewer's right
    float roll = 0.0f; // degrees, clockwise in its image

    Eigen::Matrix3f rotation() const; // camera (x right in the image, y down, z forward) -> room
    Eigen::Vector3f position(const DisplayPose& main) const
    {
        return offset + Eigen::Vector3f(0.0f, 0.5f * main.size.y(), 0.0f);
    }
    Eigen::Vector3f to_room(const Eigen::Vector3f& p, const DisplayPose& main) const
    {
        return rotation() * p + position(main);
    }
    Eigen::Vector3f to_camera(const Eigen::Vector3f& room, const DisplayPose& main) const
    {
        return rotation().transpose() * (room - position(main));
    }

    // Turns the camera so that it sees somebody straight ahead of it (on the camera's height, right
    // in front) where `seen` is.
    void aim_from_level_eyes(const Eigen::Vector3f& seen);

    bool operator==(const CameraMount&) const = default;
};

// The part of a display a 3D view covers, mm in the display's frame.
struct ViewRect
{
    Eigen::Vector2f center = Eigen::Vector2f::Zero();
    Eigen::Vector2f size = {597.0f, 336.0f};
};

// How the scene lies behind the display, and exaggerations of the effect.
struct WindowEffect
{
    float motion = 1.0f;                            // sideways motion of the eye, multiplied; 1: like a real window
    float relief = 1.0f;                            // depth of the scene, multiplied; 1: undistorted
    float behind = 0.0f;                            // depth of the camera's target behind the display, in view heights
    float rest_distance = 650.0f;                   // mm: seen from here, the target is as large as in the usual view
    Eigen::Vector2f rest = Eigen::Vector2f::Zero(); // mm in the room: where the viewer usually is
    bool centered_at_rest = false; // from `rest`, the view is straight ahead (not from in front of the display)
};

// The eye the scene is drawn for, given where the viewer's eyes really are (room). All displays draw
// one scene for this one eye, so the exaggerations keep their images consistent. `main_rect`: the
// view on the main display.
Eigen::Vector3f virtual_eye(const Eigen::Vector3f& eye, const ViewRect& main_rect, const WindowEffect& effect);

// The view through `rect` for an eye in the display's frame (mm).
WindowView window_view(const Eigen::Vector3f& eye, const ViewRect& rect);
// The same on the main display, where the camera's target may lie behind the display.
WindowView main_window_view(const Eigen::Vector3f& virtual_eye, const ViewRect& rect, const WindowEffect& effect);

// The usual symmetric view of a camera, as a window (to blend from and to).
WindowView neutral_window(const Camera& camera);
WindowView blend(const WindowView& a, const WindowView& b, float t);

// The camera for a view on another display that shows the scene of `main` (which has a window, for
// `main_rect` on the main display), continued around the corner: the same scene in the same room.
// The result has no `window` yet: window_view() of the eye in the frame of `other`.
Camera camera_for_display(const Camera& main, const ViewRect& main_rect, const DisplayPose& other,
                          const ViewRect& other_rect);

} // namespace mesh_tools::viewer::parallax

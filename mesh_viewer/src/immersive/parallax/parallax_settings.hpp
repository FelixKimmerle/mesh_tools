#pragma once

#include "room.hpp"
#include "tracking/camera_source.hpp"
#include "tracking/head_tracker.hpp"

#include <filesystem>
#include <string>
#include <vector>

namespace mesh_tools::viewer::parallax
{

// Whose eyes a display follows when several people are in view. A display can only be right for one
// position at a time.
enum class ViewerChoice
{
    Stay,    // the first one, until they leave; then the nearest
    Nearest, // to this display
    Facing,  // whoever turns their face to this display
    Pinned,  // one person (clicked in the camera view)
    Middle,  // the point between everybody: a bit wrong for all
};

// Another display that continues the scene (its own window).
struct OutputSettings
{
    bool open = false;
    std::string display;   // name of the display it goes to; empty: the first free one
    bool auto_size = true; // the size the display reports, else pose.size
    DisplayPose pose{.size = {597.0f, 336.0f}, .center = {-610.0f, 0.0f, 80.0f}, .yaw = 15.0f};
    // The scene in the room, continued from the main display (the images fit together, but the
    // mesh may not reach this display). False: the mesh itself, in the middle of this display.
    bool continue_scene = false;
    bool same_viewer = true; // the viewer of the main display
    ViewerChoice viewer = ViewerChoice::Facing;

    bool operator==(const OutputSettings&) const = default;
};

constexpr float least_behind = -1.0f, most_behind = 2.0f; // ParallaxSettings::behind

struct ParallaxSettings
{
    // The effect (WindowEffect)
    float motion = 1.0f;
    float relief = 1.0f;
    float behind = 0.0f;
    float rest_distance = 650.0f;
    bool centered_at_rest = false;
    Eigen::Vector2f rest = Eigen::Vector2f::Zero();
    bool box = true; // a grid box behind each display: shows the mapping, and gives a stronger impression of depth

    // Following the eyes
    float smoothing = 1.0f;    // EyeFilter
    float latency_ms = 7.0f;   // from the camera's image being ready to the light of the display: predicted
    bool auto_latency = true;  // automatic_latency_ms() sets it
    float glide_ms = 25.0f;    // the image follows the eyes with this time constant (between camera images)
    float hold_seconds = 3.0f; // nobody in view: keep the last view for this long, then return to the rest

    ViewerChoice viewer = ViewerChoice::Stay;

    // The hardware
    tracking::CameraConfig camera;
    tracking::HeadTrackerSettings tracker{.camera_fov = 62.0f};
    CameraMount mount;
    bool auto_display_size = true; // the size the display reports, else display_size
    Eigen::Vector2f display_size = {597.0f, 336.0f};
    std::vector<OutputSettings> outputs;

    // The camera picture in the 3D view
    bool show_camera = true;
    bool mirror = true;
    float camera_view_width = 0.28f; // fraction of the view's width

    bool operator==(const ParallaxSettings&) const = default;
};

// How far to look ahead, from the time between two images of the camera. In the dark it exposes for as long as that,
// so an image shows where somebody was half of it earlier. More than needed is worse than less: it magnifies the
// noise and overshoots.
float automatic_latency_ms(float camera_interval_ms);

// A small text file of `name=value` lines in the per-user data directory. Unknown names are ignored,
// missing ones keep their default. (Switching the mode on is not saved: the camera never starts by
// itself.)
std::string to_text(const ParallaxSettings& settings);
ParallaxSettings parallax_settings_from_text(const std::string& text);
void save_parallax_settings(const ParallaxSettings& settings, const std::filesystem::path& path);
ParallaxSettings load_parallax_settings(const std::filesystem::path& path);

} // namespace mesh_tools::viewer::parallax

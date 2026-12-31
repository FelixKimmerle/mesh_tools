#pragma once

#include "immersive/parallax/parallax_controller.hpp"
#include "platform/displays.hpp"

#include <imgui.h>

#include <vector>

namespace mesh_tools::viewer
{

// What the panel shows but does not own.
struct ParallaxPanelInfo
{
    const std::vector<DisplayInfo>* displays = nullptr;
    SDL_DisplayID main_display = 0;
    bool placement_exact = true; // false: the desktop does not tell where the window is (Wayland)
    bool fullscreen = false;
};

struct ParallaxPanelActions
{
    bool toggle = false; // switch the mode on / off
    bool toggle_fullscreen = false;
};

// State of the panel that is not a setting.
struct ParallaxPanelState
{
    float known_distance = 600.0f; // mm, for the calibration
    std::vector<tracking::CameraInfo> cameras;
    bool cameras_listed = false;
};

// The "Parallax" panel: effect, viewers, calibration, camera, displays, and a map of the room.
ParallaxPanelActions draw_parallax_panel(parallax::ParallaxController& parallax, const ParallaxPanelInfo& info,
                                         ParallaxPanelState& state, bool* open);

// The slider for ParallaxSettings::behind.
void behind_glass_slider(float& behind);

// The camera picture with what was found in it, in a small window of its own that starts in the
// bottom left corner of the view [view_min, view_max]. Clicking a face makes that person the viewer.
void draw_camera_view(parallax::ParallaxController& parallax, ImTextureID picture, ImVec2 view_min, ImVec2 view_max);

} // namespace mesh_tools::viewer

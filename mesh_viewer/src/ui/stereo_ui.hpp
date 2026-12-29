#pragma once

#include "immersive/stereo/stereo_settings.hpp"
#include "platform/displays.hpp"
#include "render/stereo_picture.hpp"

#include <optional>
#include <string>

namespace mesh_tools::viewer
{

// About the last picture.
struct StereoFigures
{
    float eye_distance = 0.0f; // on the display, mm
    // How far the pictures for the eyes are apart there, as a share of the picture's width (stereo::EyePair).
    float nearest = 0.0f;
    float farthest = 0.0f;
};

// What the panel shows but does not own.
struct StereoPanelInfo
{
    bool enabled = false;
    const DisplayInfo* display = nullptr; // that shows the window; null: unknown
    bool parallax = false;                // the parallax view is on, too
    bool headset = false;                 // VR is on, too
    StereoFigures figures;
};

// The "Stereo" panel: glasses, colors, depth, and the calibration for this display. `test`: the picture for it that is
// shown instead of the scene. True: switch the mode on / off.
bool draw_stereo_panel(stereo::StereoSettings& settings, const StereoPanelInfo& info,
                       std::optional<StereoPicture::Test>& test, bool* open);

// What to look for in such a picture.
std::string stereo_test_text(StereoPicture::Test test);

} // namespace mesh_tools::viewer

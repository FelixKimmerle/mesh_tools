#pragma once

#include "scene_hands.hpp"

#include <filesystem>
#include <string>

namespace mesh_tools::viewer::headset
{

// What the 3D view on the monitor shows while somebody wears the headset.
enum class MonitorView
{
    RightEye, // what they see
    LeftEye,
    BothEyes, // the two pictures as they are sent to the headset, with some figures
    Scene,    // the usual view, with them in it
};

struct HeadsetSettings
{
    SceneHands::Settings hands;
    float resolution = 1.0f; // of the pictures, relative to what the runtime recommends
    int msaa_samples = 4;
    bool floor = true; // a grid on the floor of the room
    MonitorView monitor = MonitorView::RightEye;
    bool steady = true;          // RightEye, LeftEye: without the trembling of the head
    float field_of_view = 65.0f; // RightEye, LeftEye: vertical, degrees
    int monitor_interval = 2;    // draw the window with every n-th picture of the headset

    bool operator==(const HeadsetSettings&) const = default;
};

// One `name=value` per line. Unknown names are ignored, missing ones keep their defaults.
std::string to_text(const HeadsetSettings& settings);
HeadsetSettings headset_settings_from_text(const std::string& text);

void save_headset_settings(const HeadsetSettings& settings, const std::filesystem::path& path);
HeadsetSettings load_headset_settings(const std::filesystem::path& path); // the defaults if there is no file

} // namespace mesh_tools::viewer::headset

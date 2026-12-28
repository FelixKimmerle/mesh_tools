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

// The view gets narrower while a stick moves a scene around the viewer, and they see the floor of their
// room beside it: against dizziness.
enum class Comfort
{
    Off,
    Light,
    Strong,
};

// What the buttons do, on a card beside each controller.
enum class Hints
{
    WithMenu, // and in the first seconds
    Always,
    Never,
};

struct HeadsetSettings
{
    SceneHands::Settings hands;
    Comfort comfort = Comfort::Light;
    Hints hints = Hints::WithMenu;
    bool label_pointed = true; // ID labels also on what a hand points at, not only on the selection
    float resolution = 1.0f;   // of the pictures, relative to what the runtime recommends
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

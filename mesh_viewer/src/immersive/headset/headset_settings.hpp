#pragma once

#include "picture_pace.hpp"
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
    Off,      // nothing: all of the computer for the headset
};

// The view gets narrower while a stick moves a scene around the viewer, and they see the floor of their
// room beside it: against dizziness.
enum class Comfort
{
    Off,
    Light,
    Strong,
};

// What the buttons do, on a card beside each controller. Until somebody switches them with a stick
// (SceneHands::Feedback::flying_stick_click).
enum class Hints
{
    AtFirst, // for a while after the headset was put on
    Always,
    Never,
};

// Lines about as thin as a pixel flicker while the head moves.
enum class CalmLines
{
    Off,
    Filter,   // each picture is made a bit softer (EyePicture::set_calm())
    OverTime, // each picture is mixed into the ones before it (PictureHistory): calmer, and sharper than the filter
};

struct HeadsetSettings
{
    SceneHands::Settings hands;
    Comfort comfort = Comfort::Light;
    Hints hints = Hints::AtFirst;
    bool label_pointed = true;   // ID labels also on what a hand points at, not only on the selection
    float resolution = 1.0f;     // of the pictures, relative to what the runtime recommends
    bool auto_resolution = true; // PicturePace sets it, as high as the GPU can
    float gpu_budget = float(PicturePace::default_budget); // for that: share of the time between two pictures
    float picture_rate = 0.0f; // pictures per second, see nearest_rate(); 0: up to the headset
    int msaa_samples = 2;
    CalmLines calm_lines = CalmLines::OverTime;
    float sharpness = 0.5f; // of calm lines
    // How much is saved around the middle of the pictures, 0 (drawn like the middle) to 1: the middle gets smaller, and
    // from a half on what is around it gets fewer pixels, too. The lenses blur it, and software that streams the
    // pictures to the headset (WiVRn) sends fewer pixels of it: several of them become one, which smooths it anyway.
    float outer_saving = 0.5f;
    bool floor = true; // a grid on the floor of the room
    MonitorView monitor = MonitorView::RightEye;
    bool steady = true;          // RightEye, LeftEye: without the trembling of the head
    float field_of_view = 65.0f; // RightEye, LeftEye: vertical, degrees
    int monitor_interval = 2;    // draw the window with every n-th picture of the headset (less often if it is slow)
    std::string mesh_folder;     // that a mesh was opened from in VR the last time (UTF-8)

    bool operator==(const HeadsetSettings&) const = default;
};

// One `name=value` per line. Unknown names are ignored, missing ones keep their defaults.
std::string to_text(const HeadsetSettings& settings);
HeadsetSettings headset_settings_from_text(const std::string& text);

void save_headset_settings(const HeadsetSettings& settings, const std::filesystem::path& path);
HeadsetSettings load_headset_settings(const std::filesystem::path& path); // the defaults if there is no file

} // namespace mesh_tools::viewer::headset

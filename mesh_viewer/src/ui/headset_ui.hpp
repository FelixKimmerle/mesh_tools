#pragma once

#include "immersive/headset/headset_session.hpp"
#include "immersive/headset/headset_settings.hpp"
#include "immersive/headset/picture_times.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

// How things are, for the panel and the figures in the view.
struct HeadsetStatus
{
    bool enabled = false;
    bool connected = false;
    bool worn = false;
    std::string problem; // not connected: why
    headset::HeadsetInfo info;
    uint32_t picture_width = 0, picture_height = 0; // of each eye
    double pictures_per_second = 0.0;
    double gpu_ms = 0.0;                          // both eyes
    double gpu_share = 0.0;                       // of the time, that the automatic resolution aims at now (0: off)
    headset::PictureRate rate;                    // that is asked for
    const headset::PictureTimes* times = nullptr; // of the last ones
    headset::RuntimeWork runtime;
    double head_height = 0.0;     // m
    double meters_per_unit = 1.0; // of the scene, in the room
    double scene_size = 0.0;      // in the room, m
    std::array<headset::SceneHands::Activity, 2> hands{};
    std::array<bool, 2> hands_tracked{};
    size_t moved_parts = 0;
};

// Pictures per second that can be chosen, from slow to fast.
std::vector<headset::PictureRate> choices_of_rate(const HeadsetStatus& status);

// Why some of the last pictures were late (see picture_plot()).
void picture_times_text(const HeadsetStatus& status);

// "2088 x 2296 per eye (95 %)".
std::string picture_size_text(const HeadsetStatus& status);
// The figures as a few lines of text.
std::string headset_figures(const HeadsetStatus& status);

struct HeadsetPanelActions
{
    bool toggle = false;
    bool place = false;        // the scene in front of the viewer
    bool return_parts = false; // all parts back to their places
    bool resolution = false;   // changed, and let go
};

// The "VR" panel: connection, what the monitor shows, the scene in the room, picture, controls.
HeadsetPanelActions draw_headset_panel(headset::HeadsetSettings& settings, const HeadsetStatus& status, bool* open);

const char* monitor_view_name(headset::MonitorView view);

// "3.20 m", "70.0 cm", "1.24 km".
std::string length_text(double meters);

// A row of the table of controls.
struct ControlHint
{
    std::string button;
    std::string action;
};
std::vector<ControlHint> headset_controls(const headset::HeadsetSettings& settings);

} // namespace mesh_tools::viewer

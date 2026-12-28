#pragma once

#include "immersive/headset/headset_session.hpp"
#include "immersive/headset/headset_settings.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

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
    double pictures_per_second = 0.0;
    double gpu_ms = 0.0;          // both eyes
    uint64_t late = 0;            // pictures that missed their time
    double head_height = 0.0;     // m
    double meters_per_unit = 1.0; // of the scene, in the room
    double scene_size = 0.0;      // in the room, m
    std::array<headset::SceneHands::Activity, 2> hands{};
    std::array<bool, 2> hands_tracked{};
    size_t moved_parts = 0;
};

// The figures as a few lines of text.
std::string headset_figures(const HeadsetStatus& status);

struct HeadsetPanelActions
{
    bool toggle = false;
    bool place = false;        // the scene in front of the viewer
    bool return_parts = false; // all parts back to their places
    bool reconnect = false;    // a setting changed that needs a new session
};

// The "VR" panel: connection, what the monitor shows, the scene in the room, picture, controls.
HeadsetPanelActions draw_headset_panel(headset::HeadsetSettings& settings, const HeadsetStatus& status, bool* open);

const char* monitor_view_name(headset::MonitorView view);

} // namespace mesh_tools::viewer

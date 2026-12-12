#pragma once

namespace mesh_tools::viewer
{

// Settings of the whole application (all views), shown in the Settings panel's Application
// section. Kept in the layout file only when save_layout is on (application.cpp).
struct AppSettings
{
    // Draw only when something changes (input, animations, playback, loading).
    bool render_on_demand = true;
    // Synchronize presentation with the display refresh rate (VK_PRESENT_MODE_FIFO_KHR).
    // Off: uncapped frame rate (MAILBOX / IMMEDIATE when supported).
    bool vsync = true;
    // Multisample anti-aliasing of the 3D views: 1 (off), 2, 4 or 8 samples per pixel (the device
    // may support fewer: the largest supported count up to this one is used).
    int msaa_samples = 4;
    // Background work (loading, filters, exploded geometry) shows its progress bars and "working"
    // indicators only once it has run this long: short jobs (a step loading during playback)
    // would only flicker.
    float progress_delay_ms = 100.0f;
    // On exit, save the window layout and these settings, and restore them on the next start.
    // Off: only "off" is saved and the next start uses the defaults.
    bool save_layout = false;
    // Set by the "Reset layout" button: the default layout is built again (not saved).
    bool reset_layout = false;
};

} // namespace mesh_tools::viewer

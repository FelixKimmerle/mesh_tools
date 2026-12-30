#include "parallax_settings.hpp"

#include "platform/settings_text.hpp"

#include <algorithm>
#include <cmath>
#include <format>

namespace mesh_tools::viewer::parallax
{

namespace
{

// Lists every setting once; `io` writes or reads it.
template <typename Io> void visit(Io& io, ParallaxSettings& s)
{
    io("motion", s.motion, 0.0f, 5.0f);
    io("relief", s.relief, 0.1f, 5.0f);
    io("behind", s.behind, least_behind, most_behind);
    io("rest_distance", s.rest_distance, 100.0f, 10000.0f);
    io("centered_at_rest", s.centered_at_rest);
    io("rest_x", s.rest.x(), -5000.0f, 5000.0f);
    io("rest_y", s.rest.y(), -5000.0f, 5000.0f);
    io("box", s.box);
    io("smoothing", s.smoothing, 0.0f, 10.0f);
    io("latency_ms", s.latency_ms, 0.0f, 150.0f);
    io("auto_latency", s.auto_latency);
    io("glide_ms", s.glide_ms, 0.0f, 500.0f);
    io("hold_seconds", s.hold_seconds, 0.0f, 60.0f);
    io("viewer", s.viewer, ViewerChoice::Middle);
    io("camera", s.camera.source);
    io("camera_width", s.camera.width, 160, 7680);
    io("camera_height", s.camera.height, 120, 4320);
    io("camera_fps", s.camera.fps, 1, 240);
    io("camera_hold_rate", s.camera.hold_frame_rate);
    io("camera_quarter_turns", s.camera.quarter_turns, 0, 3);
    io("camera_fov", s.tracker.camera_fov, 20.0f, 150.0f);
    io("eye_distance", s.tracker.eye_distance, 40.0f, 90.0f);
    io("max_people", s.tracker.max_people, 1, 8);
    io("detector_size", s.tracker.detector_size, 160, 1920);
    io("detection_interval", s.tracker.detection_interval, 0.05f, 10.0f);
    io("mount_x", s.mount.offset.x(), -5000.0f, 5000.0f);
    io("mount_y", s.mount.offset.y(), -5000.0f, 5000.0f);
    io("mount_z", s.mount.offset.z(), -5000.0f, 5000.0f);
    io("mount_tilt", s.mount.tilt, -90.0f, 90.0f);
    io("mount_yaw", s.mount.yaw, -180.0f, 180.0f);
    io("mount_roll", s.mount.roll, -180.0f, 180.0f);
    io("auto_display_size", s.auto_display_size);
    io("display_width", s.display_size.x(), 50.0f, 10000.0f);
    io("display_height", s.display_size.y(), 50.0f, 10000.0f);
    io("show_camera", s.show_camera);
    io("mirror", s.mirror);
    io("camera_view_width", s.camera_view_width, 0.1f, 1.0f);
    int outputs = static_cast<int>(s.outputs.size());
    io("outputs", outputs, 0, 8);
    s.outputs.resize(static_cast<size_t>(outputs));
    for (size_t i = 0; i < s.outputs.size(); ++i)
    {
        OutputSettings& o = s.outputs[i];
        const std::string p = std::format("output{}_", i + 1);
        io(p + "open", o.open);
        io(p + "display", o.display);
        io(p + "auto_size", o.auto_size);
        io(p + "width", o.pose.size.x(), 50.0f, 10000.0f);
        io(p + "height", o.pose.size.y(), 50.0f, 10000.0f);
        io(p + "x", o.pose.center.x(), -20000.0f, 20000.0f);
        io(p + "y", o.pose.center.y(), -20000.0f, 20000.0f);
        io(p + "z", o.pose.center.z(), -20000.0f, 20000.0f);
        io(p + "yaw", o.pose.yaw, -180.0f, 180.0f);
        io(p + "pitch", o.pose.pitch, -90.0f, 90.0f);
        io(p + "continue_scene", o.continue_scene);
        io(p + "same_viewer", o.same_viewer);
        io(p + "viewer", o.viewer, ViewerChoice::Middle);
    }
}

} // namespace

float automatic_latency_ms(float camera_interval_ms)
{
    // Found by trying: 7 ms with 30 images per second (faster cameras: the same), 45 ms with 15 in a dark room.
    constexpr float bright = 1000.0f / 30.0f, dark = 1000.0f / 15.0f;
    const float t = std::max((camera_interval_ms - bright) / (dark - bright), 0.0f);
    return std::min(std::lerp(7.0f, 45.0f, t), 100.0f);
}

std::string to_text(const ParallaxSettings& settings)
{
    SettingsWriter w{"mesh_viewer: parallax view"};
    ParallaxSettings copy = settings;
    visit(w, copy);
    return w.text();
}

ParallaxSettings parallax_settings_from_text(const std::string& text)
{
    ParallaxSettings s;
    SettingsReader r(text);
    visit(r, s);
    return s;
}

void save_parallax_settings(const ParallaxSettings& settings, const std::filesystem::path& path)
{
    write_settings_file(path, to_text(settings));
}

ParallaxSettings load_parallax_settings(const std::filesystem::path& path)
{
    return parallax_settings_from_text(read_settings_file(path));
}

} // namespace mesh_tools::viewer::parallax

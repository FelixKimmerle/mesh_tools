#include "headset_settings.hpp"

#include "platform/settings_text.hpp"

namespace mesh_tools::viewer::headset
{

namespace
{

// Lists every setting once; `io` writes or reads it.
template <typename Io> void visit(Io& io, HeadsetSettings& s)
{
    io("size", s.hands.size, 0.1f, 5.0f);
    io("keep_level", s.hands.keep_level);
    io("turn_step", s.hands.turn_step, 5.0f, 90.0f);
    io("speed", s.hands.speed, 0.25f, 4.0f);
    io("swap_sticks", s.hands.swap_sticks);
    io("smoothing", s.hands.smoothing, 0.0f, 10.0f);
    io("smooths", s.hands.smooths, SceneHands::Smooths::EveryMovement);
    io("grow_inside", s.hands.grow_inside);
    io("comfort", s.comfort, Comfort::Strong);
    io("hints", s.hints, Hints::Never);
    io("label_pointed", s.label_pointed);
    io("resolution", s.resolution, 0.4f, 1.5f);
    io("auto_resolution", s.auto_resolution);
    io("gpu_budget", s.gpu_budget, 0.5f, 1.0f);
    io("picture_rate", s.picture_rate, 0.0f, 120.0f);
    io("msaa_samples", s.msaa_samples, 1, 8);
    io("calm_lines", s.calm_lines, CalmLines::OverTime);
    io("sharpness", s.sharpness, 0.0f, 1.0f);
    io("outer_saving", s.outer_saving, 0.0f, 1.0f);
    io("floor", s.floor);
    io("monitor", s.monitor, MonitorView::Off);
    io("steady", s.steady);
    io("field_of_view", s.field_of_view, 30.0f, 110.0f);
    io("monitor_interval", s.monitor_interval, 1, 8);
    io("mesh_folder", s.mesh_folder);
}

} // namespace

std::string to_text(const HeadsetSettings& settings)
{
    SettingsWriter w{"mesh_viewer: VR headset"};
    HeadsetSettings copy = settings;
    visit(w, copy);
    return w.text();
}

HeadsetSettings headset_settings_from_text(const std::string& text)
{
    HeadsetSettings s;
    SettingsReader r(text);
    visit(r, s);
    return s;
}

void save_headset_settings(const HeadsetSettings& settings, const std::filesystem::path& path)
{
    write_settings_file(path, to_text(settings));
}

HeadsetSettings load_headset_settings(const std::filesystem::path& path)
{
    return headset_settings_from_text(read_settings_file(path));
}

} // namespace mesh_tools::viewer::headset

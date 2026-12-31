#include "stereo_settings.hpp"

#include "platform/settings_text.hpp"

#include <algorithm>
#include <format>

namespace mesh_tools::viewer::stereo
{

namespace
{

template <typename Io> void visit_color(Io& io, const std::string& name, Eigen::Vector3f& color)
{
    io(name + "_red", color.x(), 0.0f, 1.0f);
    io(name + "_green", color.y(), 0.0f, 1.0f);
    io(name + "_blue", color.z(), 0.0f, 1.0f);
}

// Lists every setting once; `io` writes or reads it.
template <typename Io> void visit(Io& io, StereoSettings& s)
{
    io("glasses", s.glasses, Glasses::Own);
    visit_color(io, "own_left", s.own_lenses.left);
    visit_color(io, "own_right", s.own_lenses.right);
    io("swap_eyes", s.swap_eyes);
    io("method", s.method, ColorMethod::Gray);
    io("saturation", s.saturation, 0.0f, 2.0f);
    io("field_of_view", s.field_of_view, least_field_of_view, most_field_of_view);
    io("eye_distance", s.depth.eye_distance, 0.0f, 200.0f);
    io("automatic_depth", s.depth.limited);
    io("most_depth", s.depth.most_depth, 0.0f, 0.2f);
    io("in_front", s.depth.in_front, DepthSettings::least, DepthSettings::most);
    int displays = int(s.displays.size());
    io("displays", displays, 0, 32);
    s.displays.resize(size_t(displays));
    for (size_t i = 0; i < s.displays.size(); ++i)
    {
        DisplayCalibration& d = s.displays[i];
        const std::string display = std::format("display{}_", i + 1);
        io(display + "name", d.display);
        io(display + "gamma", d.gamma, 1.0f, 4.0f);
        io(display + "width", d.width, 0.0f, 20000.0f);
        io(display + "distance", d.distance, 0.0f, 20000.0f);
        constexpr std::array names{"red_cyan", "green_magenta", "own"};
        for (size_t g = 0; g < kinds_of_glasses; ++g)
        {
            LensCalibration& c = d.lenses[g];
            const std::string lens = display + names[g] + "_";
            io(lens + "left_leak", c.left_leak, 0.0f, 0.9f);
            io(lens + "right_leak", c.right_leak, 0.0f, 0.9f);
            io(lens + "lift_black", c.lift_black, 0.0f, 1.0f);
            io(lens + "balance", c.balance, -1.0f, 1.0f);
        }
    }
}

} // namespace

DisplayCalibration StereoSettings::calibration(const std::string& display) const
{
    const auto known =
        std::find_if(displays.begin(), displays.end(), [&](const auto& d) { return d.display == display; });
    return known != displays.end() ? *known : DisplayCalibration{.display = display};
}

void StereoSettings::set_calibration(const DisplayCalibration& calibration)
{
    std::erase_if(displays, [&](const auto& d) { return d.display == calibration.display; });
    if (calibration != DisplayCalibration{.display = calibration.display})
    {
        displays.push_back(calibration);
    }
}

Mix StereoSettings::mix(const std::string& display) const
{
    DisplayCalibration c = calibration(display);
    return make_mix({.glasses = glasses,
                     .own_lenses = own_lenses,
                     .swap_eyes = swap_eyes,
                     .method = method,
                     .saturation = saturation,
                     .calibration = c.with(glasses),
                     .gamma = c.gamma});
}

std::string to_text(const StereoSettings& settings)
{
    SettingsWriter w{"mesh_viewer: stereo"};
    StereoSettings copy = settings;
    visit(w, copy);
    return w.text();
}

StereoSettings stereo_settings_from_text(const std::string& text)
{
    StereoSettings s;
    SettingsReader r(text);
    visit(r, s);
    return s;
}

void save_stereo_settings(const StereoSettings& settings, const std::filesystem::path& path)
{
    write_settings_file(path, to_text(settings));
}

StereoSettings load_stereo_settings(const std::filesystem::path& path)
{
    return stereo_settings_from_text(read_settings_file(path));
}

} // namespace mesh_tools::viewer::stereo

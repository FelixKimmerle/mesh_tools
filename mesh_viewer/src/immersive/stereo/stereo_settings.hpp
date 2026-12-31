#pragma once

#include "render/anaglyph.hpp"
#include "stereo_eyes.hpp"

#include <array>
#include <filesystem>
#include <string>
#include <vector>

namespace mesh_tools::viewer::stereo
{

// What was tried out for one display: its colors are its own, and so is what the lenses do with them.
struct DisplayCalibration
{
    std::string display; // DisplayInfo::name
    float gamma = 2.2f;
    float width = 0.0f;    // mm, of its picture; 0: what the display says (a projector does not know)
    float distance = 0.0f; // mm, from there to those who watch; 0: the usual
    std::array<LensCalibration, kinds_of_glasses> lenses = {
        usual_calibration(Glasses::RedCyan), usual_calibration(Glasses::GreenMagenta), usual_calibration(Glasses::Own)};

    LensCalibration& with(Glasses glasses)
    {
        return lenses[size_t(glasses)];
    }
    bool operator==(const DisplayCalibration&) const = default;
};

constexpr float least_field_of_view = 5.0f, most_field_of_view = 90.0f; // degrees

struct StereoSettings
{
    Glasses glasses = Glasses::RedCyan;
    Lenses own_lenses;
    bool swap_eyes = false;
    ColorMethod method = ColorMethod::Best;
    float saturation = 1.0f;
    float field_of_view = 45.0f; // degrees, from the top to the bottom of a view
    DepthSettings depth;
    std::vector<DisplayCalibration> displays; // that differ from the usual

    DisplayCalibration calibration(const std::string& display) const;
    void set_calibration(const DisplayCalibration& calibration);
    Mix mix(const std::string& display) const;

    bool operator==(const StereoSettings&) const = default;
};

// One `name=value` per line. Unknown names are ignored, missing ones keep their defaults.
std::string to_text(const StereoSettings& settings);
StereoSettings stereo_settings_from_text(const std::string& text);

void save_stereo_settings(const StereoSettings& settings, const std::filesystem::path& path);
StereoSettings load_stereo_settings(const std::filesystem::path& path); // the defaults if there is no file

} // namespace mesh_tools::viewer::stereo

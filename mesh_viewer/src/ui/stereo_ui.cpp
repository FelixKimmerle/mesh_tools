#include "stereo_ui.hpp"

#include "panel_names.hpp"
#include "parallax_ui.hpp"
#include "theme.hpp"
#include "widgets.hpp"

#include <imgui.h>
#include <imgui_internal.h> // FindWindowByName

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <numbers>
#include <utility>

namespace mesh_tools::viewer
{

namespace
{

using stereo::ColorMethod;
using stereo::DisplayCalibration;
using stereo::Glasses;
using stereo::LensCalibration;
using stereo::StereoSettings;
using Test = StereoPicture::Test;

void dim_text(const std::string& text)
{
    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetColorU32(ImGuiCol_TextDisabled));
    widgets::wrapped_text(text);
    ImGui::PopStyleColor();
}

// As a percentage.
bool percent_slider(const char* label, float& share, float least, float most, const char* format = "%.0f %%")
{
    float percent = 100.0f * share;
    const bool changed = ImGui::SliderFloat(label, &percent, least, most, format);
    if (changed)
    {
        share = 0.01f * percent;
    }
    return changed;
}

void glasses_section(StereoSettings& s)
{
    ImGui::SeparatorText("Glasses");
    int glasses = int(s.glasses);
    const char* names[] = {"Red / cyan", "Green / magenta", "Other colors"};
    ImGui::Combo("Lenses", &glasses, names, IM_ARRAYSIZE(names));
    s.glasses = Glasses(glasses);
    widgets::item_tooltip("Left / right, as you wear them");
    if (s.glasses == Glasses::Own)
    {
        constexpr ImGuiColorEditFlags flags = ImGuiColorEditFlags_Float | ImGuiColorEditFlags_NoAlpha;
        ImGui::ColorEdit3("Left lens", s.own_lenses.left.data(), flags);
        widgets::item_tooltip("How much of the display's red, green and blue light gets through, 0 to 1. Try it out: "
                              "hold the lens before something red, green and blue on the display");
        ImGui::ColorEdit3("Right lens", s.own_lenses.right.data(), flags);
    }
    widgets::checkbox("Swap left and right (Shift+S)", &s.swap_eyes);
    widgets::item_tooltip("If near things seem far away: these glasses are the other way round");
}

void colors_section(StereoSettings& s)
{
    ImGui::SeparatorText("Colors");
    int method = int(s.method);
    const char* names[] = {"Best match", "Plain", "Half color", "Gray"};
    ImGui::Combo("Method", &method, names, IM_ARRAYSIZE(names));
    s.method = ColorMethod(method);
    widgets::item_tooltip(
        "An eye sees only what its lens lets through, so no colors are quite right.\n"
        "Best match: as similar as possible, brightness first (least squares, by E. Dubois)\n"
        "Plain: each lens gets its colors of the picture. The strongest colors, but red or blue things flicker, "
        "because they are bright for one eye and dark for the other\n"
        "Half color: like Plain, with shades of gray for the left eye: calmer\n"
        "Gray: no colors, the calmest and best for depth");
    percent_slider("Color strength", s.saturation, 0.0f, 150.0f);
    widgets::item_tooltip("Less makes strong colors flicker less, and the depth easier to see");
}

void depth_section(StereoSettings& s, const StereoPanelInfo& info)
{
    ImGui::SeparatorText("Depth");
    stereo::DepthSettings& d = s.depth;
    const bool camera = !info.parallax && !info.headset; // the view is that of the camera
    if (info.behind_glass)
    {
        behind_glass_slider(*info.behind_glass);
    }
    else
    {
        using stereo::DepthSettings;
        percent_slider("In front", d.in_front, 100.0f * DepthSettings::least, 100.0f * DepthSettings::most);
        widgets::item_tooltip("Where the mesh stands. Shift + mouse wheel in the 3D view changes it, too; the wheel "
                              "alone changes the size.\n"
                              "0 %: just behind the display\n"
                              "30 %: in the display, a bit of it comes out\n"
                              "100 %: just in front of the display\n"
                              "More or less: further out, or further behind");
    }
    widgets::checkbox("Limit the depth", &d.limited);
    widgets::item_tooltip("The eyes move closer together in the scene when the nearest and the farthest thing would be "
                          "too far apart on the display to be seen as one. Off: as deep as a real thing of this size, "
                          "which is soon too much to look at when you zoom in");
    percent_slider("Most depth", d.most_depth, 0.0f, 8.0f, "%.1f %%");
    widgets::item_tooltip("How far the pictures for the two eyes may be apart, of the width of the view. More: deeper, "
                          "and things come further out of the display. Less: easier to look at, with weaker ghosts");
    ImGui::SliderFloat("Eye distance", &d.eye_distance, 0.0f, 100.0f, "%.0f mm");
    widgets::item_tooltip("Of those who watch: 63 mm on average, children 50 to 60. The scene never gets deeper than "
                          "real things of its size would be. More exaggerates");
    if (info.seen_distance)
    {
        ImGui::LabelText("Distance", "%.0f cm (camera)", 0.1f * *info.seen_distance);
        widgets::item_tooltip("From the display to your eyes, as the camera of the parallax view sees it, for what is "
                              "told below and in the view. Not right? See \"Calibration\" in the Parallax panel.\n"
                              "Without the parallax view, or with nobody in front of the camera, you set it here");
    }
    else
    {
        float distance = 0.1f * info.viewer_distance;
        if (ImGui::SliderFloat("Distance", &distance, 30.0f, 1000.0f, "%.0f cm", ImGuiSliderFlags_Logarithmic))
        {
            DisplayCalibration c = s.calibration(info.display ? info.display->name : std::string());
            c.distance = 10.0f * std::max(distance, 1.0f);
            s.set_calibration(c);
        }
        widgets::item_tooltip("From this display to those who watch, saved for each display. It changes only what is "
                              "told below and in the view, and \"As seen from my place\". Until it is set: the resting "
                              "position of the parallax view. While the camera of the parallax view sees you, its "
                              "distance counts");
    }
    ImGui::BeginDisabled(!camera);
    ImGui::SliderFloat("Field of view", &s.field_of_view, stereo::least_field_of_view, stereo::most_field_of_view,
                       "%.0f°");
    ImGui::EndDisabled();
    widgets::item_tooltip("From the top to the bottom of the view. Large: near things look much larger than far ones, "
                          "as from very close. Small: calmer, as from further away. The mesh stays as large as it is. "
                          "(The parallax view uses the place of your eyes.)");
    const float seen =
        stereo::seen_angle(info.figures.height, info.viewer_distance) * 180.0f / std::numbers::pi_v<float>;
    ImGui::BeginDisabled(!camera || !info.enabled || info.figures.height <= 0.0f);
    if (ImGui::Button("As seen from my place"))
    {
        s.field_of_view = std::clamp(seen, stereo::least_field_of_view, stereo::most_field_of_view);
    }
    ImGui::EndDisabled();
    widgets::item_tooltip(
        std::format("{:.0f}°, the angle that the view fills from the distance above: the mesh has the "
                    "shape of a real thing that stands there",
                    seen));
    if (info.enabled && info.figures.height > 0.0f)
    {
        dim_text(std::format("Now: {}", stereo_depth_text(info.figures, info.viewer_distance)));
        widgets::item_tooltip(std::format("The pictures for the eyes are {:+.1f} mm apart on the display for the "
                                          "nearest thing and {:+.1f} mm for the farthest one (less than 0: in front)",
                                          info.figures.nearest, info.figures.farthest));
    }
}

// A button for a picture to look at, which stays down.
void test_button(const char* label, Test shows, std::optional<Test>& test)
{
    const bool on = test == shows;
    if (on)
    {
        ImGui::PushStyleColor(ImGuiCol_Button, toggle_on_color());
    }
    if (ImGui::Button(label, ImVec2(ImGui::GetContentRegionAvail().x, 0.0f)))
    {
        test = on ? std::nullopt : std::optional(shows);
    }
    if (on)
    {
        ImGui::PopStyleColor();
        widgets::wrapped_text(stereo_test_text(shows));
    }
}

void calibration_section(StereoSettings& s, const StereoPanelInfo& info, std::optional<Test>& test)
{
    ImGui::SeparatorText("Calibration");
    const std::string display = info.display ? info.display->name : std::string();
    DisplayCalibration c = s.calibration(display);
    LensCalibration& lens = c.with(s.glasses);
    dim_text(std::format("For the display {} and these glasses. Each step shows a picture to look at; click again to "
                         "see the scene.",
                         display.empty() ? "in use" : display));
    ImGui::BeginDisabled(!info.enabled);
    test_button("1  Which eye is which", Test::WhichEye, test);
    test_button("2  Shades of gray (without glasses)", Test::Curve, test);
    ImGui::EndDisabled();
    ImGui::SliderFloat("Gamma", &c.gamma, 1.4f, 3.0f, "%.2f");
    widgets::item_tooltip("Of the display: 2.2 is usual, 2.4 for many TVs");
    ImGui::BeginDisabled(!info.enabled);
    test_button("3  Ghosts for the left eye", Test::GhostsLeft, test);
    ImGui::EndDisabled();
    percent_slider("Remove, left", lens.left_leak, 0.0f, 50.0f, "%.1f %%");
    widgets::item_tooltip("How bright the right eye's picture shines through the left lens");
    ImGui::BeginDisabled(!info.enabled);
    test_button("4  Ghosts for the right eye", Test::GhostsRight, test);
    ImGui::EndDisabled();
    percent_slider("Remove, right", lens.right_leak, 0.0f, 50.0f, "%.1f %%");
    widgets::item_tooltip("How bright the left eye's picture shines through the right lens");
    ImGui::BeginDisabled(!info.enabled);
    test_button("5  Brightness for each eye", Test::Balance, test);
    ImGui::EndDisabled();
    float balance = 100.0f * lens.balance;
    if (ImGui::SliderFloat("Balance", &balance, -80.0f, 80.0f,
                           balance < -0.5f  ? "left %.0f %%"
                           : balance > 0.5f ? "right -%.0f %%"
                                            : "even"))
    {
        lens.balance = 0.01f * balance;
    }
    widgets::item_tooltip("Makes the brighter side darker");
    ImGui::BeginDisabled(!info.enabled);
    test_button("6  How much depth is comfortable", Test::Depth, test);
    ImGui::EndDisabled();
    ImGui::Spacing();
    percent_slider("Brighter black", lens.lift_black, 0.0f, 100.0f);
    widgets::item_tooltip("Ghosts can only be taken away from something that is not black. 100 %: no ghosts in dark "
                          "places, but less contrast. Judge it with the scene; a gray background (Settings) does the "
                          "same");
    const std::optional<Eigen::Vector2f> known = info.display ? info.display->size_mm : std::nullopt;
    bool automatic = c.width <= 0.0f;
    if (widgets::checkbox("Size as the display says", &automatic))
    {
        c.width = automatic ? 0.0f : known ? known->x() : 600.0f;
    }
    if (automatic)
    {
        dim_text(known ? std::format("{:.0f} mm wide", known->x()) : "It does not say; assuming 600 mm");
    }
    else
    {
        ImGui::DragFloat("Picture width", &c.width, 1.0f, 50.0f, 20000.0f, "%.0f mm", ImGuiSliderFlags_AlwaysClamp);
    }
    widgets::item_tooltip(
        "The size of the picture decides how far the eyes are apart in it. Measure it for a projector");
    if (ImGui::Button("Reset the calibration"))
    {
        c = {.display = display};
    }
    if (c != s.calibration(display))
    {
        s.set_calibration(c);
    }
}

} // namespace

std::string stereo_depth_text(const StereoFigures& figures, float viewer_distance)
{
    const auto place = [&](float apart) -> std::string {
        const std::optional<float> behind = stereo::seen_behind(apart, 63.0f, viewer_distance);
        if (!behind)
        {
            return "too far behind";
        }
        const float cm = 0.1f * std::abs(*behind);
        const char* side = *behind < 0.0f ? "in front" : "behind";
        return cm < 0.5f    ? "on the display"
               : cm < 99.5f ? std::format("{:.0f} cm {}", cm, side)
                            : std::format("{:.1f} m {}", 0.01f * cm, side);
    };
    return std::format("nearest {}, farthest {}", place(figures.nearest), place(figures.farthest));
}

std::string stereo_test_text(Test test)
{
    switch (test)
    {
    case Test::WhichEye:
        return "The left eye sees the circle, the right eye the square.\nThe other way round? \"Swap left and "
               "right\". (A faint shadow of the other one is a ghost.)";
    case Test::Curve:
        return "Without the glasses, from a step back: the circles should be as bright as the lines.\nToo dark: "
               "more gamma. Too bright: less.";
    case Test::GhostsLeft:
        return "Close the right eye: the left one should see no squares, only an even area.\nBright squares: remove "
               "more. Dark squares: less.";
    case Test::GhostsRight:
        return "Close the left eye: the right one should see no squares, only an even area.\nBright squares: remove "
               "more. Dark squares: less.";
    case Test::Balance:
        return "With both eyes: the two squares should be equally bright.\nMove \"Balance\" to the side of the "
               "brighter one.";
    case Test::Depth:
        return "The rings stand behind each other, the left one is the nearest.\nIs one of them double, or tiring to "
               "look at? Less \"Most depth\".";
    }
    return {};
}

bool draw_stereo_panel(StereoSettings& settings, const StereoPanelInfo& info, std::optional<Test>& test, bool* open)
{
    bool toggle = false;
    // (not in the default layout of older layout files: a tab beside Settings then)
    if (const ImGuiWindow* beside = ImGui::FindWindowByName(panel_names::settings); beside && beside->DockId)
    {
        ImGui::SetNextWindowDockID(beside->DockId, ImGuiCond_FirstUseEver);
    }
    ImGui::SetNextWindowSize(ImVec2(24.0f * ImGui::GetFontSize(), 40.0f * ImGui::GetFontSize()),
                             ImGuiCond_FirstUseEver);
    if (ImGui::Begin(panel_names::stereo, open))
    {
        bool on = info.enabled;
        toggle = widgets::checkbox("Stereo (S)", &on);
        widgets::item_tooltip("A picture for each eye, for glasses with colored lenses: everybody who wears them sees "
                              "the scene in depth");
        if (info.parallax)
        {
            dim_text("With the parallax view: the picture is made for the eyes of one person. For everybody else it "
                     "moves and is distorted: switch it off (P) for a group.");
        }
        if (info.headset)
        {
            dim_text("With VR: those without a headset see what \"On the monitor\" in the VR panel says, in depth.");
        }
        ImGui::PushItemWidth(widgets::item_width_for_labels({"Color strength", "Behind the glass"}));
        glasses_section(settings);
        colors_section(settings);
        depth_section(settings, info);
        calibration_section(settings, info, test);
        ImGui::PopItemWidth();
        ImGui::Spacing();
        if (ImGui::Button("Reset all but the calibration"))
        {
            settings = {.displays = std::move(settings.displays)};
        }
        widgets::item_tooltip("The settings are saved when the viewer closes and restored on the next start.");
    }
    ImGui::End();
    return toggle;
}

} // namespace mesh_tools::viewer

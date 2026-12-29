#include "headset_ui.hpp"

#include "panel_names.hpp"
#include "picture_plot.hpp"
#include "widgets.hpp"

#include <imgui.h>
#include <imgui_internal.h> // FindWindowByName

#include <algorithm>
#include <cmath>
#include <format>

namespace mesh_tools::viewer
{

namespace
{

using headset::CalmLines;
using headset::HeadsetSettings;
using headset::MonitorView;
using headset::SceneHands;

constexpr ImU32 problem_color = IM_COL32(240, 150, 60, 230);

const char* activity_name(SceneHands::Activity activity)
{
    switch (activity)
    {
    case SceneHands::Activity::Idle:
        return "free";
    case SceneHands::Activity::InReach:
        return "in reach of the scene";
    case SceneHands::Activity::Pointing:
        return "points at the scene";
    case SceneHands::Activity::Armed:
        return "waits for a flick";
    case SceneHands::Activity::Holding:
        return "holds";
    }
    return "";
}

void status_section(const HeadsetStatus& s)
{
    if (!s.enabled)
    {
        ImGui::TextDisabled("Off.");
        if (!s.problem.empty())
        {
            ImGui::PushStyleColor(ImGuiCol_Text, problem_color);
            widgets::wrapped_text(s.problem);
            ImGui::PopStyleColor();
        }
        return;
    }
    if (!s.connected)
    {
        ImGui::PushStyleColor(ImGuiCol_Text, problem_color);
        widgets::wrapped_text(s.problem.empty() ? "Looking for a headset ..." : s.problem);
        ImGui::PopStyleColor();
        if (!s.problem.empty())
        {
            widgets::wrapped_text(
                "Linux: start WiVRn on this computer and connect the headset with the WiVRn app in it. "
                "Windows: start Meta Horizon Link (or SteamVR) and connect the headset.");
            ImGui::TextDisabled("Trying again ...");
        }
        return;
    }
    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetColorU32(ImGuiCol_TextDisabled));
    widgets::wrapped_text(headset_figures(s));
    ImGui::PopStyleColor();
}

void monitor_section(HeadsetSettings& s)
{
    ImGui::SeparatorText("On the monitor");
    int view = static_cast<int>(s.monitor);
    const char* names[] = {monitor_view_name(MonitorView::RightEye), monitor_view_name(MonitorView::LeftEye),
                           monitor_view_name(MonitorView::BothEyes), monitor_view_name(MonitorView::Scene),
                           monitor_view_name(MonitorView::Off)};
    ImGui::Combo("View (Shift+V)", &view, names, IM_ARRAYSIZE(names));
    s.monitor = static_cast<MonitorView>(view);
    widgets::item_tooltip("What the 3D view here shows while somebody wears the headset.\n"
                          "Right eye, left eye: what they see\n"
                          "Both eyes: the pictures as they are sent to the headset, with figures\n"
                          "Spectator: the person in the scene, seen from beside them; drag and zoom as usual\n"
                          "Off: nothing, so that a slow computer has more time for the headset");
    ImGui::BeginDisabled(s.monitor != MonitorView::RightEye && s.monitor != MonitorView::LeftEye);
    widgets::checkbox("Calm picture", &s.steady);
    widgets::item_tooltip("Without the small, fast movements of the head, which are tiring to watch on a monitor");
    ImGui::SliderFloat("Field of view", &s.field_of_view, 30.0f, 110.0f, "%.0f°");
    ImGui::EndDisabled();
    ImGui::SliderInt("Every n-th picture", &s.monitor_interval, 1, 4);
    widgets::item_tooltip("The window is drawn with every n-th picture of the headset, which goes first. Higher: less "
                          "work for the computer. While it is busy, at most every 4th");
}

void scene_section(HeadsetSettings& s, const HeadsetStatus& status, HeadsetPanelActions& actions)
{
    ImGui::SeparatorText("The scene in the room");
    ImGui::BeginDisabled(!status.worn);
    if (ImGui::Button("Put it in front of the viewer"))
    {
        actions.place = true;
    }
    ImGui::EndDisabled();
    widgets::item_tooltip("Like A on a controller");
    widgets::same_line_if_fits(widgets::button_width("Parts back"));
    ImGui::BeginDisabled(status.moved_parts == 0);
    if (ImGui::Button("Parts back"))
    {
        actions.return_parts = true;
    }
    ImGui::EndDisabled();
    widgets::item_tooltip("All meshes back to their places in the scene");
    ImGui::SliderFloat("Size", &s.hands.size, 0.1f, 5.0f, "%.2f m", ImGuiSliderFlags_Logarithmic);
    widgets::item_tooltip("Of the scene when it is put in front of the viewer");
    widgets::checkbox("Push close walls away", &s.hands.grow_inside);
    widgets::item_tooltip("Inside a mesh: when they stop with walls less than a meter around them, the scene is "
                          "enlarged around their head "
                          "until the walls are 1.5 m away. The picture stays the same, but walls right before the eyes "
                          "are tiring to look "
                          "at, and shake with every tiny movement of the head");
    ImGui::SliderFloat("Smoothing", &s.hands.smoothing, 0.0f, 10.0f, "%.1f");
    widgets::item_tooltip("Of the hands while they hold something. Higher: trembles less, but follows slow movements "
                          "later. 0: exactly like the hand");
    using Smooths = headset::SceneHands::Smooths;
    bool every = s.hands.smooths == Smooths::EveryMovement;
    widgets::checkbox("Smooth every movement", &every);
    s.hands.smooths = every ? Smooths::EveryMovement : Smooths::Trembling;
    widgets::item_tooltip("On: what is held starts and stops softly like something heavy, and glides on for a moment "
                          "after it was let go. Off: it keeps still in a trembling hand and stays with one that moves; "
                          "smoothing above 3 takes larger movements for trembling, too");
    ImGui::Checkbox("Keep level", &s.hands.keep_level);
    widgets::item_tooltip(
        "For maps and other places to stand in: the scene is straightened as it lies now and stays upright. The hands "
        "drag it by the ground, and twisting the wrist turns it like a knob. Off: it turns with the hands in every "
        "direction");
    ImGui::SliderFloat("Turn by", &s.hands.turn_step, 5.0f, 90.0f, "%.0f°");
    widgets::item_tooltip("One step of the stick to the left or right, for somebody who stands in the scene");
    ImGui::SliderFloat("Speed", &s.hands.speed, 0.25f, 4.0f, "%.2f x", ImGuiSliderFlags_Logarithmic);
    widgets::item_tooltip("Of flying, turning and zooming with the sticks");
    int comfort = static_cast<int>(s.comfort);
    const char* comforts[] = {"off", "narrower view", "much narrower"};
    ImGui::Combo("Comfort", &comfort, comforts, IM_ARRAYSIZE(comforts));
    s.comfort = static_cast<headset::Comfort>(comfort);
    widgets::item_tooltip("While a stick moves a scene around the viewer, they see only the middle of it, and the "
                          "floor of their own room beside it: against dizziness");
    widgets::checkbox("Fly with the right stick", &s.hands.swap_sticks);
    widgets::item_tooltip("And turn and zoom with the left one");
    int hints = static_cast<int>(s.hints);
    const char* hint_names[] = {"with the menu", "always", "never"};
    ImGui::Combo("Hints", &hints, hint_names, IM_ARRAYSIZE(hint_names));
    s.hints = static_cast<headset::Hints>(hints);
    widgets::item_tooltip("What the buttons do, on a card beside each controller");
    widgets::checkbox("Grid on the floor", &s.floor);
    widgets::item_tooltip("At the height of the real floor, lines every 50 cm");
}

void rate_choice(HeadsetSettings& s, const HeadsetStatus& status)
{
    const std::vector<headset::PictureRate> rates = choices_of_rate(status);
    const auto text = [](float rate) { return rate > 0.0f ? std::format("{:.0f}", rate) : std::string("automatic"); };
    if (ImGui::BeginCombo("Pictures per second", text(s.picture_rate).c_str()))
    {
        if (ImGui::Selectable("automatic", s.picture_rate == 0.0f))
        {
            s.picture_rate = 0.0f;
        }
        for (const headset::PictureRate& rate : rates)
        {
            if (ImGui::Selectable(text(rate.drawn()).c_str(), std::abs(rate.drawn() - s.picture_rate) < 0.5f))
            {
                s.picture_rate = std::round(rate.drawn());
            }
        }
        ImGui::EndCombo();
    }
    widgets::item_tooltip(
        "What the headset offers, and half of it: then it shows each picture twice, but still turns it with the head, "
        "so that looking around stays smooth. Fewer pictures leave more time for each of them: a larger mesh, or more "
        "resolution. More: calmer to look at, if the computer is fast enough");
}

void picture_section(HeadsetSettings& s, const HeadsetStatus& status, HeadsetPanelActions& actions)
{
    ImGui::SeparatorText("Picture");
    if (status.worn && status.times)
    {
        picture_plot(*status.times, 5.0f * ImGui::GetFontSize());
    }
    rate_choice(s, status);
    float percent = 100.0f * s.resolution;
    if (ImGui::SliderFloat("Resolution", &percent, 40.0f, 150.0f, "%.0f %%"))
    {
        s.resolution = std::round(percent) / 100.0f;
        s.auto_resolution = false;
    }
    actions.resolution = actions.resolution || ImGui::IsItemDeactivatedAfterEdit();
    widgets::item_tooltip(
        "100 %: what the headset's software asks for. That is more than its displays have, because the "
        "lenses distort the picture: it is stretched in the middle, where it has to be sharp. Lower it "
        "on a slow computer");
    widgets::checkbox("Automatic resolution", &s.auto_resolution);
    widgets::item_tooltip(
        "Moves the slider: down to 60 % while pictures come too late, because that makes the room judder, and up "
        "to 100 % as long as all of them are in time. Moving it yourself switches this off");
    const int samples[] = {1, 2, 4, 8};
    const char* names[] = {"off", "2x", "4x", "8x"};
    int current = static_cast<int>(std::find(std::begin(samples), std::end(samples), s.msaa_samples) - samples);
    current = std::min(current, 3);
    if (ImGui::Combo("Anti-aliasing", &current, names, IM_ARRAYSIZE(names)))
    {
        s.msaa_samples = samples[current];
    }
    widgets::item_tooltip("Edges, colors and everything else are the settings of the 3D view");
    int calm = static_cast<int>(s.calm_lines);
    const char* calm_names[] = {"off", "filter", "over time"};
    ImGui::Combo("Calm lines", &calm, calm_names, IM_ARRAYSIZE(calm_names));
    s.calm_lines = static_cast<CalmLines>(calm);
    widgets::item_tooltip(
        "Lines about as thin as a pixel flicker while the head moves.\n"
        "Filter: the middle of the picture gets a bit softer. Hardly costs time\n"
        "Over time: each picture is mixed into the ones before it. As calm, but sharper. Takes a bit longer, but 2x "
        "or no anti-aliasing is enough with it. (With transparent surfaces the filter is used)");
    ImGui::BeginDisabled(s.calm_lines == CalmLines::Off);
    float sharpness = 100.0f * s.sharpness;
    if (ImGui::SliderFloat("Sharpness", &sharpness, 0.0f, 100.0f, "%.0f %%"))
    {
        s.sharpness = 0.01f * sharpness;
    }
    ImGui::EndDisabled();
    widgets::item_tooltip("Of calm lines. Lower: softer and calmer, higher: more contrast, but more flicker, too");
    int outer = static_cast<int>(s.outer_view);
    const char* outer_names[] = {"full", "lighter", "coarse"};
    ImGui::Combo("Outer view", &outer, outer_names, IM_ARRAYSIZE(outer_names));
    s.outer_view = static_cast<headset::OuterView>(outer);
    widgets::item_tooltip(
        "What is around the middle of the picture. The lenses blur it, and WiVRn sends fewer pixels of it.\n"
        "Full: drawn like the middle\n"
        "Lighter: without anti-aliasing. With WiVRn there is hardly a difference, and it saves a lot of time\n"
        "Coarse: with half the pixels, too, and closer to the middle. For slow computers");
    if (status.worn)
    {
        picture_times_text(status);
    }
}

void controls_section(const HeadsetSettings& settings)
{
    if (!ImGui::CollapsingHeader("Controllers", ImGuiTreeNodeFlags_DefaultOpen) || !widgets::begin_property_table("vr"))
    {
        return;
    }
    for (const ControlHint& row : headset_controls(settings))
    {
        widgets::property_row(row.button, row.action);
    }
    widgets::end_property_table();
}

} // namespace

std::string length_text(double meters)
{
    if (meters >= 1000.0)
    {
        return std::format("{:.2f} km", meters / 1000.0);
    }
    if (meters >= 1.0)
    {
        return std::format("{:.2f} m", meters);
    }
    return meters >= 0.01 ? std::format("{:.1f} cm", 100.0 * meters) : std::format("{:.2g} mm", 1000.0 * meters);
}

std::vector<headset::PictureRate> choices_of_rate(const HeadsetStatus& status)
{
    if (!status.info.rates.empty())
    {
        return headset::picture_rates(status.info.rates);
    }
    if (status.rate.headset > 0.0f)
    {
        const float own[] = {status.rate.headset};
        return headset::picture_rates(own);
    }
    const float usual[] = {72.0f, 80.0f, 90.0f, 120.0f}; // no headset yet
    return headset::picture_rates(usual);
}

void picture_times_text(const HeadsetStatus& status)
{
    if (!status.times)
    {
        return;
    }
    std::string text = headset::picture_verdict(*status.times, status.runtime);
    if (status.runtime.gpu_ms > 0.0)
    {
        text += std::format(" ({}: graphics card {:.1f} ms, encoder {:.1f} ms per picture)", status.info.runtime,
                            status.runtime.gpu_ms, status.runtime.encoder_ms);
    }
    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetColorU32(ImGuiCol_TextDisabled));
    widgets::wrapped_text(text);
    ImGui::PopStyleColor();
}

std::vector<ControlHint> headset_controls(const HeadsetSettings& settings)
{
    const bool right = settings.hands.swap_sticks; // is the hand that flies
    const char *fly = right ? "Right stick" : "Left stick", *turn = right ? "Left stick" : "Right stick";
    return {{"Grip", "hold the whole scene, near or far; pull it closer, twist it, or drag the ground"},
            {"  with the stick", "up, down: larger, smaller around the hand; left, right: turn"},
            {"Both grips", "pull apart: larger, together: smaller; turn"},
            {fly, "up, down: fly where this hand points; the further away, the faster; left, right: turn the scene, or "
                  "step aside when you stand in it"},
            {right ? "B, A" : "Y, X", "up, down"},
            {turn, "left, right: turn the scene, or yourself when you stand in it; up, down: larger, smaller "
                   "around what you point at"},
            {"Trigger, short", "select a mesh, again: its element; with ID labels the element at once"},
            {"Trigger, held", "take the mesh out; far away: flick the wrist up or pull, and it comes"},
            {right ? "X" : "A", "the scene in front of you again"},
            {right ? "Y" : "B", "undo the last movement"},
            {"Menu (left)", "this menu; the grip carries it elsewhere"}};
}

const char* monitor_view_name(MonitorView view)
{
    switch (view)
    {
    case MonitorView::RightEye:
        return "Right eye";
    case MonitorView::LeftEye:
        return "Left eye";
    case MonitorView::BothEyes:
        return "Both eyes";
    case MonitorView::Scene:
        return "Spectator";
    case MonitorView::Off:
        return "Off";
    }
    return "";
}

std::string picture_size_text(const HeadsetStatus& s)
{
    std::string out = std::format("{} x {} per eye", s.picture_width, s.picture_height);
    if (s.info.recommended_width > 0)
    {
        out += std::format(" ({:.0f} %)", 100.0 * s.picture_width / s.info.recommended_width);
    }
    return out;
}

std::string headset_figures(const HeadsetStatus& s)
{
    std::string out = std::format("{} ({})\n{}", s.info.headset, s.info.runtime, picture_size_text(s));
    if (!s.worn)
    {
        return out + "\nNobody wears it.";
    }
    out += std::format(", {:.0f} pictures/s, {} late in the last {:.0f} s, GPU {:.1f} ms\n", s.pictures_per_second,
                       s.times ? s.times->late() : 0, headset::PictureTimes::seconds, s.gpu_ms);
    out += std::format("Eyes {} above the floor; the scene is {} wide, 1 unit = {}\n", length_text(s.head_height),
                       length_text(s.scene_size), length_text(s.meters_per_unit));
    const auto hand = [&](size_t i) { return s.hands_tracked[i] ? activity_name(s.hands[i]) : "not seen"; };
    out += std::format("Left hand: {}; right hand: {}", hand(0), hand(1));
    if (s.moved_parts > 0)
    {
        out += std::format("; {} mesh{} moved", s.moved_parts, s.moved_parts == 1 ? "" : "es");
    }
    return out;
}

HeadsetPanelActions draw_headset_panel(HeadsetSettings& settings, const HeadsetStatus& status, bool* open)
{
    HeadsetPanelActions actions;
    // (not in the default layout of older layout files: a tab beside Settings then)
    if (const ImGuiWindow* beside = ImGui::FindWindowByName(panel_names::settings); beside && beside->DockId)
    {
        ImGui::SetNextWindowDockID(beside->DockId, ImGuiCond_FirstUseEver);
    }
    ImGui::SetNextWindowSize(ImVec2(24.0f * ImGui::GetFontSize(), 40.0f * ImGui::GetFontSize()),
                             ImGuiCond_FirstUseEver);
    if (ImGui::Begin(panel_names::headset, open))
    {
        bool on = status.enabled;
        if (widgets::checkbox("VR headset (V)", &on))
        {
            actions.toggle = true;
        }
        widgets::item_tooltip("The scene stands in your room: walk around it, look inside, move it with your hands");
        status_section(status);
        ImGui::PushItemWidth(widgets::item_width_for_labels({"Every n-th picture", "Pictures per second"}));
        monitor_section(settings);
        scene_section(settings, status, actions);
        picture_section(settings, status, actions);
        ImGui::PopItemWidth();
        controls_section(settings);
        ImGui::Spacing();
        if (ImGui::Button("Reset all of this"))
        {
            actions.resolution = true;
            settings = {};
        }
        widgets::item_tooltip("The settings are saved when the viewer closes and restored on the next start.");
    }
    ImGui::End();
    return actions;
}

} // namespace mesh_tools::viewer

#include "headset_ui.hpp"

#include "panel_names.hpp"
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
                           monitor_view_name(MonitorView::BothEyes), monitor_view_name(MonitorView::Scene)};
    ImGui::Combo("View (Shift+V)", &view, names, IM_ARRAYSIZE(names));
    s.monitor = static_cast<MonitorView>(view);
    widgets::item_tooltip("What the 3D view here shows while somebody wears the headset.\n"
                          "Right eye, left eye: what they see\n"
                          "Both eyes: the pictures as they are sent to the headset, with figures\n"
                          "Spectator: the person in the scene, seen from beside them; drag and zoom as usual");
    ImGui::BeginDisabled(s.monitor != MonitorView::RightEye && s.monitor != MonitorView::LeftEye);
    widgets::checkbox("Calm picture", &s.steady);
    widgets::item_tooltip("Without the small, fast movements of the head, which are tiring to watch on a monitor");
    ImGui::SliderFloat("Field of view", &s.field_of_view, 30.0f, 110.0f, "%.0f°");
    ImGui::EndDisabled();
    ImGui::SliderInt("Every n-th picture", &s.monitor_interval, 1, 4);
    widgets::item_tooltip("The window is drawn with every n-th picture of the headset, which goes first. Higher: less "
                          "work for the computer");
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
    int upright = static_cast<int>(s.hands.upright);
    const char* names[] = {"large landscapes", "always", "never"};
    ImGui::Combo("Keep level", &upright, names, IM_ARRAYSIZE(names));
    s.hands.upright = static_cast<SceneHands::Upright>(upright);
    widgets::item_tooltip(
        "What the hands cannot tilt. By default that is a landscape (a height map, for example) that is larger than "
        "4 m: a place to stand in. Every other scene can be tilted at any size, also from inside");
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

void picture_section(HeadsetSettings& s, HeadsetPanelActions& actions)
{
    ImGui::SeparatorText("Picture");
    float percent = 100.0f * s.resolution;
    ImGui::SliderFloat("Resolution", &percent, 40.0f, 150.0f, "%.0f %%");
    s.resolution = std::round(percent) / 100.0f;
    actions.resolution = actions.resolution || ImGui::IsItemDeactivatedAfterEdit();
    widgets::item_tooltip(
        "100 %: what the headset's software asks for. That is more than its displays have, because the "
        "lenses distort the picture: it is stretched in the middle, where it has to be sharp. Lower it "
        "on a slow computer");
    const int samples[] = {1, 2, 4, 8};
    const char* names[] = {"off", "2x", "4x", "8x"};
    int current = static_cast<int>(std::find(std::begin(samples), std::end(samples), s.msaa_samples) - samples);
    current = std::min(current, 3);
    if (ImGui::Combo("Anti-aliasing", &current, names, IM_ARRAYSIZE(names)))
    {
        s.msaa_samples = samples[current];
    }
    widgets::item_tooltip("Edges, colors and everything else are the settings of the 3D view");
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

std::vector<ControlHint> headset_controls(const HeadsetSettings& settings)
{
    const bool right = settings.hands.swap_sticks; // is the hand that flies
    const char *fly = right ? "Right stick" : "Left stick", *turn = right ? "Left stick" : "Right stick";
    return {{"Grip", "hold the whole scene, near or far; pull it closer, twist it, or drag the ground"},
            {"  with the stick", "up, down: larger, smaller around the hand; left, right: turn"},
            {"Both grips", "pull apart: larger, together: smaller; turn"},
            {fly, "fly where this hand points; the further away, the faster"},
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
    }
    return "";
}

std::string headset_figures(const HeadsetStatus& s)
{
    std::string out =
        std::format("{} ({})\n{} x {} per eye", s.info.headset, s.info.runtime, s.info.eye_width, s.info.eye_height);
    if (!s.worn)
    {
        return out + "\nNobody wears it.";
    }
    out += std::format(", {:.0f} pictures/s, {} late, GPU {:.1f} ms\n", s.pictures_per_second, s.late, s.gpu_ms);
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
        ImGui::PushItemWidth(widgets::item_width_for_labels({"Every n-th picture", "View (Shift+V)"}));
        monitor_section(settings);
        scene_section(settings, status, actions);
        picture_section(settings, actions);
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

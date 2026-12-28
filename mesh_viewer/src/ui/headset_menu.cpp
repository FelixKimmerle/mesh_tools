#include "headset_menu.hpp"

#include "coloring_ui.hpp"
#include "render/view.hpp"
#include "scene/scene_object.hpp"
#include "theme.hpp"
#include "widgets.hpp"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <format>
#include <initializer_list>
#include <iterator>
#include <span>

namespace mesh_tools::viewer
{

namespace
{

using headset::Comfort;
using headset::HeadsetSettings;
using headset::Hints;
using headset::MonitorView;
using headset::SceneHands;

float unit()
{
    return ImGui::GetFontSize();
}

// Labels to the left, widgets from here on.
float column()
{
    return 8.5f * unit();
}

void label(const char* text)
{
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(text);
    ImGui::SameLine(column());
}

// What is on and what is pointed at must not look alike.
ImVec4 lit(ImVec4 color, float r, float g, float b)
{
    return {color.x + r, color.y + g, color.z + b, color.w};
}

ImVec4 pointed_button_color()
{
    return lit(ImGui::GetStyleColorVec4(ImGuiCol_Button), 0.14f, 0.14f, 0.14f);
}

bool toggle(const char* text, bool on, float width)
{
    if (on)
    {
        ImGui::PushStyleColor(ImGuiCol_Button, toggle_on_color());
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, lit(toggle_on_color(), 0.0f, 0.18f, 0.18f));
    }
    const bool clicked = ImGui::Button(text, ImVec2(width, 0.0f));
    if (on)
    {
        ImGui::PopStyleColor(2);
    }
    return clicked;
}

float share_of_row(size_t count)
{
    const float gaps = ImGui::GetStyle().ItemSpacing.x * float(count - 1);
    return (ImGui::GetContentRegionAvail().x - gaps) / float(count);
}

// Switches side by side.
void switches(const char* name, std::initializer_list<std::pair<const char*, bool*>> items)
{
    label(name);
    ImGui::PushID(name);
    const float width = share_of_row(items.size());
    bool first = true;
    for (const auto& [text, on] : items)
    {
        if (!first)
        {
            ImGui::SameLine();
        }
        first = false;
        if (toggle(text, *on, width))
        {
            *on = !*on;
        }
    }
    ImGui::PopID();
}

// One of several: buttons side by side, instead of a list that has to be opened first.
bool choice(const char* name, std::initializer_list<const char*> items, int& current)
{
    label(name);
    ImGui::PushID(name);
    const float width = share_of_row(items.size());
    bool changed = false;
    int i = 0;
    for (const char* text : items)
    {
        if (i > 0)
        {
            ImGui::SameLine();
        }
        if (toggle(text, i == current, width))
        {
            changed = i != current;
            current = i;
        }
        ++i;
    }
    ImGui::PopID();
    return changed;
}

template <typename E> void choice_of(const char* name, std::initializer_list<const char*> items, E& value)
{
    int current = static_cast<int>(value);
    if (choice(name, items, current))
    {
        value = static_cast<E>(current);
    }
}

bool slider(const char* name, float& value, float lo, float hi, const char* format, ImGuiSliderFlags flags = 0)
{
    label(name);
    ImGui::SetNextItemWidth(-1.0f);
    ImGui::PushID(name);
    const bool changed = ImGui::SliderFloat("##slider", &value, lo, hi, format, flags | ImGuiSliderFlags_NoInput);
    ImGui::PopID();
    return changed;
}

void heading(const char* text)
{
    ImGui::Dummy(ImVec2(0.0f, 0.15f * unit()));
    ImGui::SeparatorText(text);
}

void note(const std::string& text)
{
    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetColorU32(ImGuiCol_TextDisabled));
    ImGui::SetCursorPosX(column());
    widgets::wrapped_text(text);
    ImGui::PopStyleColor();
}

void scene_page(HeadsetMenuState& state, HeadsetMenuActions& actions)
{
    RenderSettings& look = state.view.settings;
    const float third = share_of_row(3);
    actions.place = ImGui::Button("In front of me (A)", ImVec2(third, 0.0f));
    ImGui::SameLine();
    ImGui::BeginDisabled(!state.can_undo);
    actions.undo = ImGui::Button("Undo (B)", ImVec2(third, 0.0f));
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(state.status.moved_parts == 0);
    actions.return_parts = ImGui::Button("Meshes back", ImVec2(third, 0.0f));
    ImGui::EndDisabled();
    label("Life size, in");
    const std::pair<const char*, double> units[] = {{"mm", 1e-3}, {"cm", 1e-2}, {"m", 1.0}, {"km", 1e3}};
    const float quarter = share_of_row(std::size(units));
    for (const auto& [name, meters] : units)
    {
        if (name != units[0].first)
        {
            ImGui::SameLine();
        }
        const bool is = std::abs(state.status.meters_per_unit / meters - 1.0) < 1e-3;
        if (toggle(name, is, quarter))
        {
            actions.true_size = meters;
        }
    }
    note(std::format("The scene is {} wide, 1 unit is {}.", length_text(state.status.scene_size),
                     length_text(state.status.meters_per_unit)));
    switches("Keep level", {{"upright, for maps", &state.settings.hands.keep_level}});

    heading("Look");
    switches("Show", {{"Faces", &look.show_surface},
                      {"Edges", &look.show_edges},
                      {"Nodes", &look.show_nodes},
                      {"Explode", &look.explode.enabled}});
    if (look.explode.enabled)
    {
        slider("Gap", look.explode.gap, 0.0f, 0.9f, "%.2f");
        look.explode.value = std::min(look.explode.value, look.explode.gap);
    }
    slider("Opacity", look.surface_opacity, 0.05f, 1.0f, "%.2f");
    if (state.colored)
    {
        label("Color by");
        const float width = share_of_row(2);
        // (the rows of an open list as far apart as buttons)
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(ImGui::GetStyle().ItemSpacing.x, 0.75f * unit()));
        draw_color_by_combos(*state.colored, &state.view, width, width);
        ImGui::PopStyleVar();
    }
    if (Transport* time = state.time; time && time->num_steps() > 1)
    {
        label("Time");
        if (toggle(time->playing ? "Pause" : "Play", time->playing, 4.0f * unit()))
        {
            time->toggle_play();
        }
        ImGui::SameLine();
        int step = static_cast<int>(time->current_step);
        ImGui::SetNextItemWidth(-1.0f);
        const std::string text = std::format("{} / {}", step + 1, time->num_steps());
        if (ImGui::SliderInt("##step", &step, 0, static_cast<int>(time->num_steps()) - 1, text.c_str(),
                             ImGuiSliderFlags_NoInput))
        {
            actions.time_step = static_cast<size_t>(step);
        }
    }

    heading("IDs");
    IdLabelSettings& ids = look.labels;
    switches("Of", {{"Nodes", &ids.nodes}, {"Edges", &ids.edges}, {"Faces", &ids.faces}, {"Elements", &ids.elements}});
    if (ids.any())
    {
        using Scope = IdLabelSettings::Scope;
        int where = !state.settings.label_pointed ? 0 : ids.scope == Scope::Everywhere ? 2 : 1;
        if (choice("Where", {"selected", "where I point", "all around it"}, where))
        {
            state.settings.label_pointed = where > 0;
            ids.scope = where == 2                       ? Scope::Everywhere
                        : ids.scope == Scope::Everywhere ? Scope::SelectionAndHover
                                                         : ids.scope;
        }
        if (where == 1)
        {
            choice_of("There", {"the face", "the whole element"}, ids.hover_target);
        }
        note(state.labels_waiting ? "Numbering edges and faces ..."
                                  : "Press the trigger shortly on an element to select it, beside everything to "
                                    "select nothing.");
    }
}

void vr_page(HeadsetMenuState& state, HeadsetMenuActions& actions)
{
    HeadsetSettings& s = state.settings;
    heading("Moving");
    choice_of("Comfort", {"off", "narrower view", "much narrower"}, s.comfort);
    slider("Speed", s.hands.speed, 0.25f, 4.0f, "%.2f x", ImGuiSliderFlags_Logarithmic);
    const float steps[] = {15.0f, 30.0f, 45.0f, 90.0f};
    int step = -1;
    for (int i = 0; i < int(std::size(steps)); ++i)
    {
        step = std::abs(steps[i] - s.hands.turn_step) < 0.5f ? i : step;
    }
    if (choice("Turn by", {"15°", "30°", "45°", "90°"}, step))
    {
        s.hands.turn_step = steps[step];
    }
    int flies = s.hands.swap_sticks ? 1 : 0;
    if (choice("Fly with", {"left stick", "right stick"}, flies))
    {
        s.hands.swap_sticks = flies == 1;
    }
    slider("Start size", s.hands.size, 0.1f, 5.0f, "%.2f m", ImGuiSliderFlags_Logarithmic);

    heading("Picture");
    float percent = 100.0f * s.resolution;
    if (slider("Resolution", percent, 40.0f, 150.0f, "%.0f %%"))
    {
        s.resolution = std::round(percent / 5.0f) * 0.05f;
    }
    actions.resolution = ImGui::IsItemDeactivatedAfterEdit();
    int samples = s.msaa_samples >= 8 ? 3 : s.msaa_samples >= 4 ? 2 : s.msaa_samples >= 2 ? 1 : 0;
    if (choice("Anti-aliasing", {"off", "2x", "4x", "8x"}, samples))
    {
        s.msaa_samples = 1 << samples;
    }
    switches("Floor", {{"grid at the height of the real floor", &s.floor}});
    choice_of("Hints", {"with the menu", "always", "never"}, s.hints);
    choice_of("Monitor", {"right eye", "left eye", "both", "spectator"}, s.monitor);

    ImGui::Dummy(ImVec2(0.0f, 0.2f * unit()));
    const HeadsetStatus& now = state.status;
    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetColorU32(ImGuiCol_TextDisabled));
    widgets::wrapped_text(std::format("{} x {} per eye, {:.0f} pictures/s, {} late, GPU {:.1f} ms", now.info.eye_width,
                                      now.info.eye_height, now.pictures_per_second, now.late, now.gpu_ms));
    ImGui::PopStyleColor();
}

void controls_page(const HeadsetSettings& settings)
{
    if (widgets::begin_property_table("controls"))
    {
        for (const ControlHint& row : headset_controls(settings))
        {
            widgets::property_row(row.button, row.action);
        }
        widgets::end_property_table();
    }
}

} // namespace

HeadsetMenuActions draw_headset_menu(HeadsetMenuState state, HeadsetMenuPage& page)
{
    HeadsetMenuActions actions;
    const ImVec2 size = ImGui::GetIO().DisplaySize;
    ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f));
    ImGui::SetNextWindowSize(size);
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(0.45f * unit(), 0.34f * unit()));
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0.3f * unit(), 0.3f * unit()));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.7f * unit(), 0.6f * unit()));
    ImGui::PushStyleVar(ImGuiStyleVar_GrabMinSize, 1.1f * unit());
    ImGui::PushStyleVar(ImGuiStyleVar_ScrollbarSize, 1.0f * unit());
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, pointed_button_color());
    if (ImGui::Begin("##menu", nullptr,
                     ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                         ImGuiWindowFlags_NoDocking))
    {
        const std::pair<const char*, HeadsetMenuPage> pages[] = {
            {"Scene", HeadsetMenuPage::Scene}, {"VR", HeadsetMenuPage::Vr}, {"Controls", HeadsetMenuPage::Controls}};
        const float width = share_of_row(std::size(pages) + 1);
        for (const auto& [name, which] : pages)
        {
            if (toggle(name, page == which, width))
            {
                page = which;
            }
            ImGui::SameLine();
        }
        actions.close = ImGui::Button("Close", ImVec2(width, 0.0f));
        ImGui::Separator();
        if (ImGui::BeginChild("##page")) // (scrolls)
        {
            switch (page)
            {
            case HeadsetMenuPage::Scene:
                scene_page(state, actions);
                break;
            case HeadsetMenuPage::Vr:
                vr_page(state, actions);
                break;
            case HeadsetMenuPage::Controls:
                controls_page(state.settings);
                break;
            }
        }
        ImGui::EndChild();
    }
    ImGui::End();
    ImGui::PopStyleColor();
    ImGui::PopStyleVar(5);
    return actions;
}

std::vector<ControlHint> control_hints(size_t hand, const HeadsetSettings& settings, const ControlSituation& now)
{
    const bool left = hand == 0;
    const bool flies = left != settings.hands.swap_sticks;
    std::vector<ControlHint> out;
    if (now.held)
    {
        out.push_back({"Stick", "enlarge, turn"});
        if (now.by_this)
        {
            out.push_back({"Wrist", "twist: turn it"});
        }
        out.push_back({now.by_this ? "Other grip" : "Grip", "pull apart: larger"});
        return out;
    }
    out.push_back({"Stick", flies ? "fly where you point" : now.object ? "turn it, zoom" : "look around, zoom"});
    out.push_back({"Trigger", "select; hold: take it"});
    out.push_back({"Grip", "hold the scene"});
    if (flies && now.up_down)
    {
        out.push_back({left ? "Y / X" : "B / A", "up / down"});
    }
    else
    {
        out.push_back({left ? "X" : "A", "in front of me"});
        out.push_back({left ? "Y" : "B", "undo"});
    }
    if (left)
    {
        out.push_back({"\xe2\x98\xb0", "menu"}); // three lines, as on the button
    }
    return out;
}

} // namespace mesh_tools::viewer

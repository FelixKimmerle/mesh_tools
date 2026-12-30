#include "headset_menu.hpp"

#include "coloring_ui.hpp"
#include "picture_plot.hpp"
#include "platform/paths.hpp"
#include "render/view.hpp"
#include "scene/mesh_folder.hpp"
#include "scene/scene.hpp"
#include "theme.hpp"
#include "widgets.hpp"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <format>
#include <initializer_list>
#include <iterator>
#include <span>
#include <system_error>
#include <vector>

namespace mesh_tools::viewer
{

namespace
{

using headset::CalmLines;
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
bool choice(const char* name, std::span<const char* const> items, int& current)
{
    label(name);
    ImGui::PushID(name);
    // All as wide as each other, or as their texts need it if that is too narrow for one of them.
    const float width = share_of_row(items.size());
    float widest = 0.0f, texts = 0.0f;
    for (const char* text : items)
    {
        const float w = ImGui::CalcTextSize(text).x;
        widest = std::max(widest, w);
        texts += w / float(items.size());
    }
    const bool equal = widest + 2.0f * ImGui::GetStyle().FramePadding.x <= width;
    bool changed = false;
    int i = 0;
    for (const char* text : items)
    {
        if (i > 0)
        {
            ImGui::SameLine();
        }
        if (toggle(text, i == current, equal ? width : width - texts + ImGui::CalcTextSize(text).x))
        {
            changed = i != current;
            current = i;
        }
        ++i;
    }
    ImGui::PopID();
    return changed;
}

bool choice(const char* name, std::initializer_list<const char*> items, int& current)
{
    return choice(name, std::span(items.begin(), items.size()), current);
}

template <typename E> void choice_of(const char* name, std::initializer_list<const char*> items, E& value)
{
    int current = static_cast<int>(value);
    if (choice(name, items, current))
    {
        value = static_cast<E>(current);
    }
}

// `beside`: room for something to the right of it.
bool slider(const char* name, float& value, float lo, float hi, const char* format, ImGuiSliderFlags flags = 0,
            float beside = 0.0f)
{
    label(name);
    ImGui::SetNextItemWidth(beside > 0.0f ? -(beside + ImGui::GetStyle().ItemSpacing.x) : -1.0f);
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
    const float width = share_of_row(4);
    actions.place = ImGui::Button("In front (A)", ImVec2(width, 0.0f));
    ImGui::SameLine();
    actions.go_inside = ImGui::Button("Go inside", ImVec2(width, 0.0f));
    ImGui::SameLine();
    ImGui::BeginDisabled(!state.can_undo);
    actions.undo = ImGui::Button("Undo (B)", ImVec2(width, 0.0f));
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(state.status.moved_parts == 0);
    actions.return_parts = ImGui::Button("Meshes back", ImVec2(width, 0.0f));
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

// With "..." for what does not fit. `start`: how much of the rest is from the beginning, 0..1.
std::string fitted(const std::string& text, float width, double start)
{
    const auto width_of = [](const std::string& s) { return ImGui::CalcTextSize(s.data(), s.data() + s.size()).x; };
    if (width_of(text) <= width)
    {
        return text;
    }
    // Where characters begin (UTF-8)
    std::vector<size_t> at;
    for (size_t i = 0; i < text.size(); ++i)
    {
        if ((static_cast<unsigned char>(text[i]) & 0xc0) != 0x80)
        {
            at.push_back(i);
        }
    }
    at.push_back(text.size());
    const size_t count = at.size() - 1;
    std::string out;
    size_t lo = 0, hi = count; // how many of them fit
    while (lo < hi)
    {
        const size_t keep = (lo + hi + 1) / 2;
        const auto first = static_cast<size_t>(double(keep) * start);
        std::string shorter = text.substr(0, at[first]) + "..." + text.substr(at[count - (keep - first)]);
        if (width_of(shorter) <= width)
        {
            lo = keep;
            out = std::move(shorter);
        }
        else
        {
            hi = keep - 1;
        }
    }
    return out;
}

// `draw`: widgets with lists that open, whose rows are as far apart as buttons.
template <typename Draw> void with_wide_lists(Draw&& draw)
{
    const float usual = ImGui::GetStyle().ItemSpacing.y, wide = 0.75f * unit();
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(ImGui::GetStyle().ItemSpacing.x, wide));
    draw();
    // (what is below them is not)
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0.0f, 0.0f));
    ImGui::SetCursorPosY(ImGui::GetCursorPosY() - (wide - usual));
    ImGui::Dummy(ImVec2(0.0f, 0.0f));
    ImGui::PopStyleVar(2);
}

// One of many: a list that opens. `items`: draws them, with ImGui::Selectable().
template <typename Items> void list_choice(const char* id, const std::string& now, Items&& items)
{
    ImGui::SetNextItemWidth(-1.0f);
    with_wide_lists([&] {
        if (ImGui::BeginCombo(id, now.c_str(), ImGuiComboFlags_HeightLarge))
        {
            items();
            ImGui::EndCombo();
        }
    });
}

// Which mesh the page is about, if there are several.
void mesh_choice(const HeadsetMenuState& state, HeadsetMenuActions& actions)
{
    const auto& objects = state.scene.objects();
    if (objects.size() < 2)
    {
        return;
    }
    label("Mesh");
    const std::string now = state.colored ? state.colored->name : "choose one ...";
    list_choice("##mesh", fitted(now, ImGui::GetContentRegionAvail().x - 4.0f * unit(), 0.6), [&] {
        for (const auto& object : objects)
        {
            ImGui::PushID(int(object->id));
            if (state.view.shows(object->id, object->visible) &&
                ImGui::Selectable(object->name.c_str(), object.get() == state.colored))
            {
                actions.select = object->id;
            }
            ImGui::PopID();
        }
    });
}

void time_rows(HeadsetMenuState& state, HeadsetMenuActions& actions)
{
    SceneObject* const mesh = state.colored;
    const bool animated = mesh && mesh->time_series && mesh->time_series->harmonic;
    if (animated || (mesh && !mesh->time_series && mesh->info.has_complex_fields()))
    {
        constexpr int steps_per_period = 48; // (from so close one sees each of the 24 that are usual on the monitor)
        int now = animated ? 1 : 0;
        if (choice("Complex data", {"amplitudes", "animated"}, now))
        {
            mesh->harmonic_request = now == 1 ? steps_per_period : 0;
        }
    }
    Transport* const time = state.time;
    if (!time || time->num_steps() < 2)
    {
        return;
    }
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
    slider("Speed", time->fps, 1.0f, 60.0f, "%.0f steps per second", ImGuiSliderFlags_Logarithmic);
}

// Arrows for a vector field.
void arrow_rows(const HeadsetMenuState& state, HeadsetMenuActions& actions)
{
    const MeshInfo& info = state.colored->info;
    const MeshArrows& arrows = state.arrows;
    std::vector<std::pair<std::string, proc::FieldLocation>> fields;
    for (const auto& [list, location] : {std::pair{&info.point_fields, proc::FieldLocation::Point},
                                         std::pair{&info.cell_fields, proc::FieldLocation::Cell}})
    {
        for (const FieldInfo& field : *list)
        {
            if (field.components == 2 || field.components == 3)
            {
                fields.emplace_back(field.name, location);
            }
        }
    }
    if (fields.empty())
    {
        note("This mesh has no vectors.");
        return;
    }
    GlyphParameters wanted = arrows.parameters;
    bool changed = false;
    label("Show");
    list_choice("##vectors", arrows.filter ? wanted.field : "none", [&] {
        if (ImGui::Selectable("none", !arrows.filter) && arrows.filter)
        {
            wanted.field.clear();
            changed = true;
        }
        for (const auto& [name, location] : fields)
        {
            const bool now = arrows.filter && wanted.field == name && wanted.location == location;
            ImGui::PushID(int(location));
            if (ImGui::Selectable(name.c_str(), now) && !now)
            {
                if (!arrows.filter)
                {
                    wanted.max_glyphs = 600; // (as many as on the monitor hide each other)
                }
                wanted.field = name;
                wanted.location = location;
                changed = true;
            }
            ImGui::PopID();
        }
    });
    if (arrows.filter && !changed)
    {
        if (arrows.glyphs)
        {
            GlyphStyle& style = arrows.glyphs->style;
            slider("Size", style.size, 0.2f, 10.0f, "%.1f x", ImGuiSliderFlags_Logarithmic);
            choice_of("Length", {"like the value", "all the same"}, style.length);
        }
        // (they are made again when the slider is let go)
        static int number = 0;
        number = ImGui::IsAnyItemActive() ? number : wanted.max_glyphs;
        label("Number");
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::SliderInt("##number", &number, 100, 50000, "about %d",
                         ImGuiSliderFlags_NoInput | ImGuiSliderFlags_Logarithmic);
        if (ImGui::IsItemDeactivatedAfterEdit())
        {
            wanted.max_glyphs = number;
            wanted.thinning = proc::GlyphThinning::Even;
            changed = true;
        }
        if (wanted.location == proc::FieldLocation::Point)
        {
            int where = wanted.surface_only ? 0 : 1;
            if (choice("Where", {"on the surface", "inside as well"}, where))
            {
                wanted.surface_only = where == 0;
                changed = true;
            }
            if (!wanted.surface_only && state.view.settings.show_surface) // (it hides those inside)
            {
                slider("Opacity", state.view.settings.surface_opacity, 0.05f, 1.0f, "%.2f");
            }
        }
        if (!arrows.problem.empty() || !arrows.glyphs || !arrows.glyphs->data)
        {
            note(arrows.problem.empty() ? "Making them ..." : arrows.problem);
        }
        else
        {
            const ValueRange range = arrows.glyphs->auto_range();
            note(std::format("{} arrows, {:.3g} to {:.3g}", arrows.glyphs->data->size(), range.min, range.max));
        }
    }
    if (changed)
    {
        actions.arrows = wanted;
    }
}

// What the simulation has calculated.
void data_page(HeadsetMenuState& state, HeadsetMenuActions& actions)
{
    mesh_choice(state, actions);
    if (state.colored)
    {
        label("Color by");
        const float width = share_of_row(2);
        with_wide_lists([&] { draw_color_by_combos(*state.colored, &state.view, width, width); });
    }
    else
    {
        const bool empty = state.scene.objects().empty();
        note(empty ? "Nothing is open." : "Choose a mesh, or point at one and press the trigger shortly.");
    }
    time_rows(state, actions); // (of any mesh)
    if (!state.colored)
    {
        return;
    }
    heading("Arrows");
    arrow_rows(state, actions);
}

std::string file_size_text(uint64_t bytes)
{
    return bytes >= 1'000'000 ? std::format("{:.1f} MB", double(bytes) / 1e6)
                              : std::format("{:.0f} kB", std::ceil(double(bytes) / 1e3));
}

// A wide button: `text` to the left, `beside` to the right.
bool list_row(const std::string& text, const std::string& beside, const ImVec4& color, bool on, float width)
{
    const bool clicked = toggle("##row", on, width);
    const ImVec2 pad = ImGui::GetStyle().FramePadding, min = ImGui::GetItemRectMin(), max = ImGui::GetItemRectMax();
    const float right = max.x - pad.x - ImGui::CalcTextSize(beside.c_str()).x;
    const std::string shown = fitted(text, right - min.x - 2.0f * pad.x, 0.6);
    ImDrawList* const list = ImGui::GetWindowDrawList();
    list->AddText(ImVec2(min.x + pad.x, min.y + pad.y), ImGui::ColorConvertFloat4ToU32(color), shown.c_str());
    list->AddText(ImVec2(right, min.y + pad.y), ImGui::GetColorU32(ImGuiCol_Text, 0.6f), beside.c_str());
    return clicked;
}

// Beside the mesh that is open, else where the last one was opened.
std::filesystem::path first_folder(const HeadsetMenuState& state)
{
    const auto& objects = state.scene.objects();
    for (auto it = objects.rbegin(); it != objects.rend(); ++it)
    {
        if (!(*it)->source.empty())
        {
            return full_path((*it)->source).parent_path();
        }
    }
    std::error_code ec;
    const std::filesystem::path last = from_utf8(state.settings.mesh_folder);
    return std::filesystem::is_directory(last, ec) ? last : std::filesystem::current_path(ec);
}

void open_page(HeadsetMenuState& state, HeadsetMenuActions& actions)
{
    MeshFolder& folder = state.folder;
    if (folder.path().empty() && !folder.reading())
    {
        folder.open(first_folder(state));
    }
    folder.update();
    const std::filesystem::path here = folder.path(); // (a click changes it)
    const float width = 4.5f * unit();
    ImGui::BeginDisabled(!here.has_relative_path());
    if (ImGui::Button("Up", ImVec2(width, 0.0f)))
    {
        folder.open(here.parent_path());
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button("Home", ImVec2(width, 0.0f)))
    {
        folder.open(home_dir());
    }
    ImGui::SameLine();
    ImGui::AlignTextToFramePadding();
    const std::string path = to_utf8(here);
    ImGui::TextUnformatted(fitted(path, ImGui::GetContentRegionAvail().x, 0.0).c_str());

    std::vector<std::pair<std::filesystem::path, ObjectId>> open;
    for (const auto& object : state.scene.objects())
    {
        if (!object->source.empty())
        {
            open.emplace_back(full_path(object->source), object->id);
        }
    }
    const bool something = !state.scene.objects().empty(), reading = state.scene.pending_imports() > 0;
    std::filesystem::path next; // (opened after the list has been drawn, which it changes)
    const float below = 2.6f * ImGui::GetTextLineHeightWithSpacing();
    // (a list for each folder, which keeps its place)
    if (ImGui::BeginChild(("##list" + path).c_str(), ImVec2(0.0f, -below)))
    {
        const std::vector<MeshFolder::Entry>& entries = folder.entries();
        ImGuiListClipper clipper;
        clipper.Begin(static_cast<int>(entries.size()));
        while (clipper.Step())
        {
            for (int i = clipper.DisplayStart; i < clipper.DisplayEnd; ++i)
            {
                const MeshFolder::Entry& entry = entries[size_t(i)];
                ImGui::PushID(i);
                const float all = ImGui::GetContentRegionAvail().x;
                if (entry.folder)
                {
                    if (list_row(entry.name + "/", "", action_color(), false, all))
                    {
                        next = entry.path;
                    }
                    ImGui::PopID();
                    continue;
                }
                const auto shown =
                    std::find_if(open.begin(), open.end(), [&](const auto& o) { return o.first == entry.path; });
                const float add = 5.0f * unit();
                if (list_row(entry.name, file_size_text(entry.size), ImGui::GetStyleColorVec4(ImGuiCol_Text),
                             shown != open.end(), something ? all - add - ImGui::GetStyle().ItemSpacing.x : all))
                {
                    actions.open = entry.path;
                    state.settings.mesh_folder = path;
                }
                if (something)
                {
                    ImGui::SameLine();
                    if (shown != open.end())
                    {
                        if (ImGui::Button("Remove", ImVec2(add, 0.0f)))
                        {
                            actions.remove = shown->second;
                        }
                    }
                    else
                    {
                        ImGui::BeginDisabled(reading); // (it would come twice)
                        if (ImGui::Button("Add", ImVec2(add, 0.0f)))
                        {
                            actions.open = entry.path;
                            actions.add = true;
                            state.settings.mesh_folder = path;
                        }
                        ImGui::EndDisabled();
                    }
                }
                ImGui::PopID();
            }
        }
        if (!folder.problem().empty())
        {
            widgets::wrapped_text(folder.problem());
        }
        else if (!path.empty() && std::all_of(entries.begin(), entries.end(), [](const auto& e) { return e.folder; }))
        {
            ImGui::TextDisabled("No meshes in this folder.");
        }
    }
    ImGui::EndChild();
    if (!next.empty())
    {
        folder.open(next);
    }

    ImGui::Separator();
    const std::vector<JobProgress::Snapshot> jobs = state.scene.jobs();
    const std::string& problem = state.scene.import_problem();
    if (!jobs.empty())
    {
        widgets::job_progress_bar(jobs.front().name, jobs.front().stage, jobs.front().fraction, -1.0f);
        return;
    }
    ImGui::PushStyleColor(ImGuiCol_Text,
                          problem.empty() ? ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled) : error_text_color());
    widgets::wrapped_text(!problem.empty() ? problem
                          : something      ? "Click on a mesh to see only that one, on \"Add\" to see it as well."
                                           : "Click on a mesh to open it.");
    ImGui::PopStyleColor();
}

void moving_page(HeadsetSettings& s)
{
    using Smooths = SceneHands::Smooths;
    const float every_width = 8.0f * unit();
    slider("Smoothing", s.hands.smoothing, 0.0f, 10.0f, s.hands.smoothing > 0.0f ? "%.1f" : "off", 0, every_width);
    ImGui::SameLine();
    if (toggle("every movement", s.hands.smooths == Smooths::EveryMovement, every_width))
    {
        s.hands.smooths = s.hands.smooths == Smooths::EveryMovement ? Smooths::Trembling : Smooths::EveryMovement;
    }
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
    switches("Room", {{"push close walls away", &s.hands.grow_inside}, {"grid on the floor", &s.floor}});
    choice_of("Hints", {"with the menu", "always", "never"}, s.hints);
}

void rate_choice(HeadsetSettings& s, const HeadsetStatus& status)
{
    std::vector<std::string> texts{"auto"};
    std::vector<float> rates{0.0f};
    int current = 0;
    for (const headset::PictureRate& rate : choices_of_rate(status))
    {
        rates.push_back(std::round(rate.drawn()));
        texts.push_back(std::format("{:.0f}", rates.back()));
        if (s.picture_rate > 0.0f && (current == 0 || std::abs(rates.back() - s.picture_rate) <
                                                          std::abs(rates[size_t(current)] - s.picture_rate)))
        {
            current = int(rates.size()) - 1;
        }
    }
    std::vector<const char*> names;
    for (const std::string& text : texts)
    {
        names.push_back(text.c_str());
    }
    if (choice("Pictures/s", names, current))
    {
        s.picture_rate = rates[size_t(current)];
    }
}

void picture_page(HeadsetMenuState& state, HeadsetMenuActions& actions)
{
    HeadsetSettings& s = state.settings;
    const HeadsetStatus& now = state.status;
    if (now.times)
    {
        picture_plot(*now.times, 7.0f * unit());
    }
    ImGui::Dummy(ImVec2(0.0f, 0.2f * unit()));
    rate_choice(s, now);
    float percent = 100.0f * s.resolution;
    const float auto_width = 4.0f * unit();
    if (slider("Resolution", percent, 40.0f, 150.0f, "%.0f %%", 0, auto_width))
    {
        s.resolution = 0.01f * std::round(percent);
        s.auto_resolution = false;
    }
    actions.resolution = ImGui::IsItemDeactivatedAfterEdit();
    ImGui::SameLine();
    if (toggle("Auto", s.auto_resolution, auto_width))
    {
        s.auto_resolution = !s.auto_resolution;
    }
    ImGui::BeginDisabled(!s.auto_resolution);
    float budget = 100.0f * s.gpu_budget;
    if (slider("GPU budget", budget, 50.0f, 100.0f, "%.0f %% of the time"))
    {
        s.gpu_budget = 0.01f * std::round(budget);
    }
    ImGui::EndDisabled();
    int samples = s.msaa_samples >= 8 ? 3 : s.msaa_samples >= 4 ? 2 : s.msaa_samples >= 2 ? 1 : 0;
    if (choice("Anti-aliasing", {"off", "2x", "4x", "8x"}, samples))
    {
        s.msaa_samples = 1 << samples;
    }
    choice_of("Calm lines", {"off", "filter", "over time"}, s.calm_lines);
    ImGui::BeginDisabled(s.calm_lines == CalmLines::Off);
    float sharpness = 100.0f * s.sharpness;
    if (slider("Sharpness", sharpness, 0.0f, 100.0f, "%.0f %%"))
    {
        s.sharpness = 0.01f * sharpness;
    }
    ImGui::EndDisabled();
    float saving = 100.0f * s.outer_saving;
    if (slider("Save outside", saving, 0.0f, 100.0f, saving > 0.0f ? "%.0f %%" : "off"))
    {
        s.outer_saving = 0.05f * std::round(saving / 5.0f);
    }
    choice_of("Monitor", {"right eye", "left eye", "both", "spectator", "off"}, s.monitor);
    ImGui::BeginDisabled(s.monitor == headset::MonitorView::Off);
    switches("Stereo", {{"on the monitor, for colored glasses", &state.window_in_stereo}});
    ImGui::EndDisabled();

    // (below everything that can be clicked: its length changes)
    ImGui::Dummy(ImVec2(0.0f, 0.2f * unit()));
    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetColorU32(ImGuiCol_TextDisabled));
    widgets::wrapped_text(std::format("{}, {:.0f} pictures/s", picture_size_text(now), now.pictures_per_second));
    ImGui::PopStyleColor();
    picture_times_text(now);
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
            {"Scene", HeadsetMenuPage::Scene},     {"Data", HeadsetMenuPage::Data},
            {"Open", HeadsetMenuPage::Open},       {"Moving", HeadsetMenuPage::Moving},
            {"Picture", HeadsetMenuPage::Picture}, {"Controls", HeadsetMenuPage::Controls}};
        const float width = share_of_row(std::size(pages) + 1);
        ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(0.1f * unit(), ImGui::GetStyle().FramePadding.y));
        for (const auto& [name, which] : pages)
        {
            if (toggle(name, page == which, width))
            {
                page = which;
            }
            ImGui::SameLine();
        }
        actions.close = ImGui::Button("Close", ImVec2(width, 0.0f));
        ImGui::PopStyleVar();
        ImGui::Separator();
        if (ImGui::BeginChild("##page")) // (scrolls)
        {
            switch (page)
            {
            case HeadsetMenuPage::Scene:
                scene_page(state, actions);
                break;
            case HeadsetMenuPage::Data:
                data_page(state, actions);
                break;
            case HeadsetMenuPage::Open:
                open_page(state, actions);
                break;
            case HeadsetMenuPage::Moving:
                moving_page(state.settings);
                break;
            case HeadsetMenuPage::Picture:
                picture_page(state, actions);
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
    out.push_back({"Stick", flies        ? now.object ? "fly, turn it" : "fly where you point"
                            : now.object ? "turn it, zoom"
                                         : "look around, zoom"});
    if (!flies && now.stick_presses)
    {
        out.push_back({"Stick in", !now.object ? "explode"
                                   : left      ? "explode; hold: right stick turns it"
                                               : "explode; hold: left stick turns it"});
    }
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

#include "pipeline_properties.hpp"

#include "coloring_ui.hpp"
#include "render/color_map.hpp"
#include "theme.hpp"
#include "widgets.hpp"

#include <imgui.h>

#include <algorithm>
#include <cstdio>
#include <format>

namespace mesh_tools::viewer
{

namespace
{

// Link-like button that selects another pipeline item.
void select_link(Scene& scene, Selection& selection, ObjectId id)
{
    if (!id)
    {
        ImGui::TextDisabled("(none)");
        return;
    }
    ImGui::PushID(static_cast<int>(id));
    ImGui::PushStyleColor(ImGuiCol_Text, link_text_color());
    if (ImGui::Selectable(scene.name_of(id).c_str(), false))
    {
        selection.set(SelectionItem::make_object(id));
    }
    ImGui::PopStyleColor();
    widgets::item_tooltip("Select");
    ImGui::PopID();
}

std::string data_size(const Scene& scene, ObjectId id)
{
    if (const SceneObject* o = scene.find(id))
    {
        return std::format("{} points, {} cells", widgets::format_count(o->info.num_points),
                           widgets::format_count(o->info.num_cells));
    }
    if (const GlyphObject* g = scene.find_glyphs(id); g && g->data)
    {
        return std::format("{} glyphs", widgets::format_count(g->data->size()));
    }
    return "-";
}

bool begin_port_table(const char* id)
{
    const ImGuiTableFlags flags = ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_RowBg |
                                  ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_NoSavedSettings;
    if (!ImGui::BeginTable(id, 4, flags))
    {
        return false;
    }
    ImGui::TableSetupColumn("Port", ImGuiTableColumnFlags_WidthStretch, 0.15f);
    ImGui::TableSetupColumn("Kind", ImGuiTableColumnFlags_WidthStretch, 0.12f);
    ImGui::TableSetupColumn("Data", ImGuiTableColumnFlags_WidthStretch, 0.4f);
    ImGui::TableSetupColumn("Size", ImGuiTableColumnFlags_WidthStretch, 0.33f);
    ImGui::TableHeadersRow();
    return true;
}

} // namespace

void draw_filter_properties(Scene& scene, Selection& selection, FilterNode& node)
{
    const ObjectId id = node.id;
    if (ImGui::CollapsingHeader("Filter", ImGuiTreeNodeFlags_DefaultOpen) && widgets::begin_property_table("##filter"))
    {
        widgets::property_row("Type", node.filter->type_name());
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::TextUnformatted("Name");
        ImGui::TableSetColumnIndex(1);
        char buffer[128];
        std::snprintf(buffer, sizeof(buffer), "%s", node.name.c_str());
        ImGui::SetNextItemWidth(-FLT_MIN);
        ImGui::InputText("##name", buffer, sizeof(buffer));
        if (ImGui::IsItemDeactivatedAfterEdit())
        {
            scene.rename_filter(id, buffer);
        }
        widgets::item_tooltip("Outputs are named <filter>/<port>");

        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::TextUnformatted("Status");
        ImGui::TableSetColumnIndex(1);
        // (a short rerun, e.g. on every step of a playing time series, keeps "up to date": no flicker)
        if (node.running() && (!node.progress || node.progress->visible()))
        {
            const auto p = node.progress ? node.progress->snapshot() : JobProgress::Snapshot{};
            widgets::job_progress_bar("Running", p.stage, p.fraction, -FLT_MIN);
        }
        else if (!node.error.empty())
        {
            ImGui::PushStyleColor(ImGuiCol_Text, error_text_color());
            widgets::wrapped_text(node.error);
            ImGui::PopStyleColor();
        }
        else
        {
            ImGui::TextUnformatted("up to date");
        }
        widgets::end_property_table();
    }

    // Inputs: which data object feeds each port; re-connectable.
    if (ImGui::CollapsingHeader("Inputs", ImGuiTreeNodeFlags_DefaultOpen) && begin_port_table("##inputs"))
    {
        const auto ports = node.filter->input_ports();
        for (size_t i = 0; i < ports.size() && i < node.inputs.size(); ++i)
        {
            ImGui::PushID(static_cast<int>(i));
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            ImGui::TextUnformatted(ports[i].name.c_str());
            ImGui::TableSetColumnIndex(1);
            ImGui::TextDisabled("%s", to_string(ports[i].kind));
            ImGui::TableSetColumnIndex(2);
            ImGui::SetNextItemWidth(-FLT_MIN);
            const ObjectId current = node.inputs[i];
            if (ImGui::BeginCombo("##input", current ? scene.name_of(current).c_str() : "(none)"))
            {
                const auto downstream = scene.dependents(id);
                for (ObjectId candidate : scene.data_objects(ports[i].kind))
                {
                    const bool cycle = std::find(downstream.begin(), downstream.end(), candidate) != downstream.end();
                    if (ImGui::Selectable(scene.name_of(candidate).c_str(), candidate == current,
                                          cycle ? ImGuiSelectableFlags_Disabled : 0) &&
                        candidate != current)
                    {
                        scene.connect(id, i, candidate);
                    }
                }
                ImGui::EndCombo();
            }
            widgets::item_tooltip("Data this filter reads. Change it to run the filter on another object.");
            ImGui::TableSetColumnIndex(3);
            ImGui::TextDisabled("%s", data_size(scene, node.inputs[i]).c_str());
            ImGui::PopID();
        }
        ImGui::EndTable();
    }

    // Outputs: the data objects this filter owns.
    if (ImGui::CollapsingHeader("Outputs", ImGuiTreeNodeFlags_DefaultOpen) && begin_port_table("##outputs"))
    {
        const auto ports = node.filter->output_ports();
        for (size_t i = 0; i < ports.size() && i < node.outputs.size(); ++i)
        {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            ImGui::TextUnformatted(ports[i].name.c_str());
            ImGui::TableSetColumnIndex(1);
            ImGui::TextDisabled("%s", to_string(ports[i].kind));
            ImGui::TableSetColumnIndex(2);
            if (node.outputs[i])
            {
                select_link(scene, selection, node.outputs[i]);
            }
            else
            {
                ImGui::TextDisabled("(not computed yet)");
            }
            ImGui::TableSetColumnIndex(3);
            ImGui::TextDisabled("%s", data_size(scene, node.outputs[i]).c_str());
        }
        ImGui::EndTable();
    }

    if (ImGui::CollapsingHeader("Parameters", ImGuiTreeNodeFlags_DefaultOpen))
    {
        const std::vector<InputData> inputs = scene.filter_inputs(node);
        ImGui::PushItemWidth(ImGui::GetContentRegionAvail().x * 0.6f);
        if (node.filter->draw_parameters(inputs))
        {
            scene.touch(id); // re-runs from the next frame; downstream follows
        }
        ImGui::PopItemWidth();
        ImGui::TextDisabled("Changes apply automatically.");
    }
}

void draw_glyph_properties(Scene& scene, Selection& selection, GlyphObject& g)
{
    if (ImGui::CollapsingHeader("Glyphs", ImGuiTreeNodeFlags_DefaultOpen) && widgets::begin_property_table("##glyphs"))
    {
        widgets::property_row("Name", g.name);
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::TextUnformatted("Produced by");
        ImGui::TableSetColumnIndex(1);
        select_link(scene, selection, g.producer);
        if (g.data)
        {
            widgets::property_row("Glyphs", std::format("{} of {} anchors", widgets::format_count(g.data->size()),
                                                        widgets::format_count(g.data->candidates)));
            widgets::property_row("|v| range",
                                  std::format("[{:.6g}, {:.6g}]", g.data->min_magnitude, g.data->max_magnitude));
            if (g.series_range.valid())
            {
                widgets::property_row(g.series_range_exact ? "|v| all steps" : "|v| steps seen",
                                      std::format("[{:.6g}, {:.6g}]", g.series_range.min, g.series_range.max));
            }
            widgets::property_row("Spacing", std::format("{:.4g}", g.data->spacing));
        }
        widgets::end_property_table();
    }

    if (!ImGui::CollapsingHeader("Display", ImGuiTreeNodeFlags_DefaultOpen))
    {
        return;
    }
    GlyphStyle& s = g.style;
    ImGui::PushItemWidth(ImGui::GetContentRegionAvail().x * 0.6f);
    ImGui::Checkbox("Visible", &g.visible);
    int length = s.length == GlyphStyle::Length::Magnitude ? 0 : 1;
    if (ImGui::Combo("Length", &length, "Proportional to |v|\0Uniform (direction only)\0"))
    {
        s.length = length == 0 ? GlyphStyle::Length::Magnitude : GlyphStyle::Length::Uniform;
    }
    ImGui::SliderFloat("Size", &s.size, 0.1f, 10.0f, "%.2f x", ImGuiSliderFlags_Logarithmic);
    widgets::item_tooltip("1: the longest glyph (or the reference |v|) spans one glyph spacing");
    if (s.length == GlyphStyle::Length::Magnitude)
    {
        ImGui::InputFloat("Reference |v|", &s.reference, 0.0f, 0.0f, "%.4g");
        s.reference = std::max(s.reference, 0.0f);
        widgets::item_tooltip("The |v| drawn one glyph spacing long; 0: the longest glyph. The same value\n"
                              "in several glyph sets puts them on one scale (e.g. real and imaginary\n"
                              "parts); a smaller one makes the bulk readable next to a few huge arrows.");
    }
    if (ImGui::Checkbox("Same scale for all steps", &s.series_scale) && !s.fixed_range)
    {
        s.range = {};
        if (s.series_scale && g.series_range.valid())
        {
            s.range = g.series_range;
        }
        else if (g.data)
        {
            s.range.add(g.data->min_magnitude);
            s.range.add(g.data->max_magnitude);
        }
    }
    widgets::item_tooltip("Time series and animated complex fields: arrow lengths and colors use the\n"
                          "largest and smallest |v| of all steps, so a vector growing linearly also looks\n"
                          "like it. Animated complex fields: exact over all phases. Series from a file: the\n"
                          "steps shown so far (final after one pass of playback). Off: each step scaled to\n"
                          "its own longest arrow.");
    ImGui::SliderFloat("Thickness", &s.thickness, 0.1f, 5.0f, "%.2f x", ImGuiSliderFlags_Logarithmic);
    widgets::item_tooltip("Shaft radius; constant for all glyphs, so short vectors stay readable");

    ImGui::SeparatorText("Color");
    ImGui::Checkbox("Color by |v|", &s.color_by_magnitude);
    if (!s.color_by_magnitude)
    {
        ImGui::ColorEdit3("Color", s.color.data(), ImGuiColorEditFlags_NoInputs);
    }
    else
    {
        const auto presets = color_map_presets();
        s.color_map = std::min(s.color_map, presets.size() - 1);
        if (ImGui::BeginCombo("Color map", presets[s.color_map].name.c_str()))
        {
            for (size_t i = 0; i < presets.size(); ++i)
            {
                if (ImGui::Selectable(presets[i].name.c_str(), i == s.color_map))
                {
                    s.color_map = i;
                }
            }
            ImGui::EndCombo();
        }
        const ImVec2 pos = ImGui::GetCursorScreenPos();
        const float w = ImGui::CalcItemWidth(), h = ImGui::GetTextLineHeight() * 0.6f;
        draw_color_map_gradient(ImGui::GetWindowDrawList(), pos, ImVec2(pos.x + w, pos.y + h), presets[s.color_map],
                                false);
        ImGui::Dummy(ImVec2(w, h));
        ImGui::Checkbox("Legend", &s.show_legend);
        widgets::item_tooltip("A color legend of the magnitude in the view");
        double lo = s.range.valid() ? s.range.min : 0.0, hi = s.range.valid() ? s.range.max : 1.0;
        bool edited = ImGui::InputDouble("Min", &lo, 0.0, 0.0, "%.6g");
        edited |= ImGui::InputDouble("Max", &hi, 0.0, 0.0, "%.6g");
        if (edited)
        {
            s.range.min = lo;
            s.range.max = hi;
        }
        if (ImGui::Button("Rescale") && g.data)
        {
            s.range = {};
            if (s.series_scale && g.series_range.valid())
            {
                s.range = g.series_range;
            }
            else
            {
                s.range.add(g.data->min_magnitude);
                s.range.add(g.data->max_magnitude);
            }
        }
    }
    ImGui::PopItemWidth();
}

} // namespace mesh_tools::viewer

#include "coloring_ui.hpp"

#include "render/color_map.hpp"
#include "scene/scene.hpp"
#include "widgets.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <string>

namespace mesh_tools::viewer
{

namespace
{

// Small marker in front of field names, like ParaView's icons: dot = point data, square = cell data.
void draw_association_marker(ImDrawList* dl, ImVec2 pos, float size, FieldAssociation association)
{
    const ImU32 col =
        association == FieldAssociation::Point ? IM_COL32(120, 200, 255, 255) : IM_COL32(255, 170, 80, 255);
    const ImVec2 c(pos.x + size * 0.5f, pos.y + size * 0.5f);
    if (association == FieldAssociation::Point)
    {
        dl->AddCircleFilled(c, size * 0.3f, col);
    }
    else
    {
        dl->AddRectFilled(ImVec2(c.x - size * 0.28f, c.y - size * 0.28f),
                          ImVec2(c.x + size * 0.28f, c.y + size * 0.28f), col);
    }
}

// Selectable with an association marker; returns true when clicked.
bool field_selectable(const char* label, FieldAssociation association, bool selected)
{
    const float h = ImGui::GetTextLineHeight();
    const ImVec2 pos = ImGui::GetCursorScreenPos();
    ImGui::PushID(int(association));
    const bool clicked = ImGui::Selectable(std::format("      {}", label).c_str(), selected);
    ImGui::PopID();
    draw_association_marker(ImGui::GetWindowDrawList(), ImVec2(pos.x, pos.y), h, association);
    if (selected)
    {
        ImGui::SetItemDefaultFocus();
    }
    return clicked;
}


} // namespace

void draw_color_map_gradient(ImDrawList* dl, ImVec2 min, ImVec2 max, const ColorMap& map, bool vertical)
{
    constexpr int segments = 48;
    auto col = [&](float t) {
        const Rgb c = map.sample(t);
        return ImGui::ColorConvertFloat4ToU32(ImVec4(c[0], c[1], c[2], 1.0f));
    };
    for (int i = 0; i < segments; ++i)
    {
        const float t0 = float(i) / segments, t1 = float(i + 1) / segments;
        if (vertical)
        {
            // t = 0 at the bottom.
            const float y0 = max.y - (max.y - min.y) * t1, y1 = max.y - (max.y - min.y) * t0;
            dl->AddRectFilledMultiColor(ImVec2(min.x, y0), ImVec2(max.x, y1), col(t1), col(t1), col(t0), col(t0));
        }
        else
        {
            const float x0 = min.x + (max.x - min.x) * t0, x1 = min.x + (max.x - min.x) * t1;
            dl->AddRectFilledMultiColor(ImVec2(x0, min.y), ImVec2(x1, max.y), col(t0), col(t1), col(t1), col(t0));
        }
    }
}

bool draw_color_map_picker(const char* label, size_t& color_map, float bar_width)
{
    const auto presets = color_map_presets();
    color_map = std::min(color_map, presets.size() - 1);
    bool changed = false;
    if (ImGui::BeginCombo(label, presets[color_map].name.c_str()))
    {
        const float h = ImGui::GetTextLineHeight();
        const float grad_w = 6.0f * h;
        for (size_t i = 0; i < presets.size(); ++i)
        {
            const ImVec2 pos = ImGui::GetCursorScreenPos();
            const float w = ImGui::GetContentRegionAvail().x;
            ImGui::PushID(int(i));
            if (ImGui::Selectable(presets[i].name.c_str(), i == color_map))
            {
                color_map = i;
                changed = true;
            }
            ImGui::PopID();
            draw_color_map_gradient(ImGui::GetWindowDrawList(), ImVec2(pos.x + w - grad_w, pos.y + 2.0f),
                                    ImVec2(pos.x + w, pos.y + h - 2.0f), presets[i], false);
        }
        ImGui::EndCombo();
    }
    const ImVec2 pos = ImGui::GetCursorScreenPos();
    const float w = bar_width > 0.0f ? bar_width : ImGui::GetContentRegionAvail().x;
    const float h = ImGui::GetTextLineHeight() * 0.6f;
    draw_color_map_gradient(ImGui::GetWindowDrawList(), pos, ImVec2(pos.x + w, pos.y + h), presets[color_map], false);
    ImGui::Dummy(ImVec2(w, h));
    return changed;
}

bool draw_color_by_combos(SceneObject& obj, View* view, float field_width, float component_width)
{
    bool changed = false;
    const ColorBy& current = view ? view->color_of(obj.id, obj.color) : obj.color;
    auto edit_color = [&]() -> ColorBy& { return view ? view->edit_color(obj.id, obj.color) : obj.color; };
    const bool harmonic = obj.time_series && obj.time_series->harmonic;
    const FieldInfo* info =
        current.active() ? obj.info.find_field(*current.association == FieldAssociation::Point, current.field)
                         : nullptr;

    // --- Field ---
    ImGui::SetNextItemWidth(field_width);
    const std::string preview = current.active()       ? "      " + current.field
                                : current.block_colors ? std::string("Block Colors")
                                                       : std::string("Solid Color");
    const ImVec2 preview_pos = ImGui::GetCursorScreenPos();
    if (ImGui::BeginCombo("##color_by", preview.c_str(), ImGuiComboFlags_HeightLarge))
    {
        if (ImGui::Selectable("Solid Color", !current.active() && !current.block_colors))
        {
            apply_solid_coloring(edit_color(), false);
            changed = true;
        }
        widgets::item_tooltip("One color for the whole object (Settings > Style > Surface color)");
        if (ImGui::Selectable("Block Colors", !current.active() && current.block_colors))
        {
            apply_solid_coloring(edit_color(), true);
            changed = true;
        }
        widgets::item_tooltip("One color per cell block");
        auto list = [&](const std::vector<FieldInfo>& fields, FieldAssociation association) {
            for (const auto& f : fields)
            {
                const bool selected =
                    current.active() && *current.association == association && current.field == f.name;
                if (field_selectable(f.name.c_str(), association, selected))
                {
                    // Scalars use their value, vectors start with the magnitude (like ParaView).
                    ColorBy& dst = edit_color();
                    apply_color_by(dst, *obj.mesh, association, f.name, f.components == 1 ? 0 : magnitude_component,
                                   obj.version, harmonic);
                    if (dst.active() && obj.time_series && obj.time_series->lock_color_range)
                    {
                        dst.range = obj.color_range(dst, true);
                    }
                    changed = true;
                }
            }
        };
        list(obj.info.point_fields, FieldAssociation::Point);
        list(obj.info.cell_fields, FieldAssociation::Cell);
        ImGui::EndCombo();
    }
    const ColorBy& after_field = view ? view->color_of(obj.id, obj.color) : obj.color;
    if (after_field.active())
    {
        const float pad = ImGui::GetStyle().FramePadding.x;
        draw_association_marker(ImGui::GetWindowDrawList(),
                                ImVec2(preview_pos.x + pad, preview_pos.y + ImGui::GetStyle().FramePadding.y),
                                ImGui::GetTextLineHeight(), *after_field.association);
    }
    widgets::item_tooltip("Color by: solid color, block colors, point data (dot) or cell data (square)");

    if (!after_field.active())
    {
        return changed;
    }
    info = obj.info.find_field(*after_field.association == FieldAssociation::Point, after_field.field);
    if (!info)
    {
        return changed;
    }

    // --- Component ---
    if (info->components > 1)
    {
        ImGui::SameLine();
        ImGui::SetNextItemWidth(component_width);
        if (ImGui::BeginCombo("##component", component_label(after_field.component, info->components).c_str()))
        {
            for (int c = magnitude_component; c < int(info->components); ++c)
            {
                if (ImGui::Selectable(component_label(c, info->components).c_str(), after_field.component == c))
                {
                    ColorBy& dst = edit_color();
                    apply_color_by(dst, *obj.mesh, after_field.association, after_field.field, c, obj.version,
                                   harmonic);
                    if (dst.active() && obj.time_series && obj.time_series->lock_color_range)
                    {
                        dst.range = obj.color_range(dst, true);
                    }
                    changed = true;
                }
            }
            ImGui::EndCombo();
        }
    }
    // --- Complex part ---
    if (info->complex)
    {
        ImGui::SameLine();
        ImGui::SetNextItemWidth(component_width);
        const ComplexPart cur_part = (view ? view->color_of(obj.id, obj.color) : obj.color).complex_part;
        if (ImGui::BeginCombo("##complex", to_string(cur_part)))
        {
            for (ComplexPart p :
                 {ComplexPart::Magnitude, ComplexPart::Real, ComplexPart::Imaginary, ComplexPart::Phase})
            {
                if (ImGui::Selectable(to_string(p), cur_part == p))
                {
                    ColorBy& dst = edit_color();
                    apply_complex_part(dst, *obj.mesh, p); // phase: cyclic color map, range [-pi, pi]
                    if (dst.active() && p != ComplexPart::Phase && obj.time_series && obj.time_series->lock_color_range)
                    {
                        dst.range = obj.color_range(dst, true);
                    }
                    changed = true;
                }
            }
            ImGui::EndCombo();
        }
    }
    return changed;
}

void draw_coloring_section(SceneObject& obj, View* view)
{
    auto current_color = [&]() -> const ColorBy& { return view ? view->color_of(obj.id, obj.color) : obj.color; };
    auto edit_color = [&]() -> ColorBy& { return view ? view->edit_color(obj.id, obj.color) : obj.color; };

    const ColorBy& init = current_color();
    const FieldInfo* info =
        init.active() ? obj.info.find_field(*init.association == FieldAssociation::Point, init.field) : nullptr;
    const int extra_combos = info ? int(info->components > 1) + int(info->complex) : 0;
    const float avail = ImGui::GetContentRegionAvail().x;
    const float spacing = ImGui::GetStyle().ItemSpacing.x;
    const float comp_w =
        ImGui::CalcTextSize("Magnitude").x + ImGui::GetFrameHeight() + 2 * ImGui::GetStyle().FramePadding.x;
    const float field_w = std::max(avail - extra_combos * (comp_w + spacing), avail * 0.4f);
    draw_color_by_combos(obj, view, field_w, comp_w);

    // --- Complex (time-harmonic) fields: play one period as time steps ---
    const bool harmonic = obj.time_series && obj.time_series->harmonic;
    bool any_complex = false;
    for (const auto* list : {&obj.info.point_fields, &obj.info.cell_fields})
    {
        for (const auto& f : *list)
        {
            any_complex = any_complex || f.complex;
        }
    }
    if (harmonic)
    {
        if (ImGui::Button("Show complex amplitudes"))
        {
            obj.harmonic_request = 0;
        }
        widgets::item_tooltip("Stop the time steps and color by the complex fields again");
    }
    else if (any_complex && !obj.time_series)
    {
        static int steps = 24;
        if (ImGui::Button("Animate one period"))
        {
            obj.harmonic_request = std::clamp(steps, 2, 3600);
        }
        widgets::item_tooltip("Play the complex fields as time steps u(t) = Re(u exp(i omega t)) over one period "
                              "(timeline at the bottom of the view; omega from the field data 'frequency' or "
                              "'mesh_bem_frequency', else t in periods)");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        ImGui::InputInt("##harmonic_steps", &steps, 4, 24);
        widgets::item_tooltip("Time steps per period");
    }

    const ColorBy& color = current_color();
    if (!color.active())
    {
        return;
    }

    // --- Color map (with gradient previews) ---
    size_t selected_map = color.color_map;
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (draw_color_map_picker("##color_map", selected_map))
    {
        edit_color().color_map = selected_map;
    }

    // --- Range ---
    const ColorBy& cur = current_color();
    double lo = cur.range.valid() ? cur.range.min : 0.0, hi = cur.range.valid() ? cur.range.max : 1.0;
    const float button_w = ImGui::CalcTextSize("Rescale").x + 2 * ImGui::GetStyle().FramePadding.x;
    const float range_w = (ImGui::GetContentRegionAvail().x - button_w - 2 * ImGui::GetStyle().ItemSpacing.x) * 0.5f;
    ImGui::SetNextItemWidth(range_w);
    bool edited = ImGui::InputDouble("##range_min", &lo, 0.0, 0.0, "%.6g");
    widgets::item_tooltip("Value mapped to the start of the color map");
    ImGui::SameLine();
    ImGui::SetNextItemWidth(range_w);
    edited |= ImGui::InputDouble("##range_max", &hi, 0.0, 0.0, "%.6g");
    widgets::item_tooltip("Value mapped to the end of the color map");
    if (edited)
    {
        ColorBy& dst = edit_color();
        dst.range.min = lo;
        dst.range.max = hi;
    }
    ImGui::SameLine();
    if (ImGui::Button("Rescale"))
    {
        ColorBy& dst = edit_color();
        dst.range = obj.color_range(dst, obj.time_series && obj.time_series->lock_color_range);
    }
    widgets::item_tooltip("Rescale the range to the data range (all steps when Lock range is on)");

    bool show_legend = current_color().show_legend;
    if (widgets::checkbox("Show legend", &show_legend))
    {
        edit_color().show_legend = show_legend;
    }
}

} // namespace mesh_tools::viewer

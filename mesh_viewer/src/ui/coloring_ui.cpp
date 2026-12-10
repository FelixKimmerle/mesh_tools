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

std::string format_value(double v)
{
    return std::format("{:.6g}", v);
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

bool draw_color_by_combos(SceneObject& obj, float field_width, float component_width)
{
    bool changed = false;
    ColorBy& color = obj.color;
    const FieldInfo* info =
        color.active() ? obj.info.find_field(*color.association == FieldAssociation::Point, color.field) : nullptr;

    // --- Field ---
    ImGui::SetNextItemWidth(field_width);
    const std::string preview = color.active()       ? "      " + color.field
                                : color.block_colors ? std::string("Block Colors")
                                                     : std::string("Solid Color");
    const ImVec2 preview_pos = ImGui::GetCursorScreenPos();
    if (ImGui::BeginCombo("##color_by", preview.c_str(), ImGuiComboFlags_HeightLarge))
    {
        if (ImGui::Selectable("Solid Color", !color.active() && !color.block_colors))
        {
            obj.set_solid_coloring(false);
            changed = true;
        }
        widgets::item_tooltip("One color for the whole object (Settings > Style > Surface color)");
        if (ImGui::Selectable("Block Colors", !color.active() && color.block_colors))
        {
            obj.set_solid_coloring(true);
            changed = true;
        }
        widgets::item_tooltip("One color per cell block");
        auto list = [&](const std::vector<FieldInfo>& fields, FieldAssociation association) {
            for (const auto& f : fields)
            {
                const bool selected = color.active() && *color.association == association && color.field == f.name;
                if (field_selectable(f.name.c_str(), association, selected))
                {
                    // Scalars use their value, vectors start with the magnitude (like ParaView).
                    obj.set_color_by(association, f.name, f.components == 1 ? 0 : magnitude_component);
                    changed = true;
                }
            }
        };
        list(obj.info.point_fields, FieldAssociation::Point);
        list(obj.info.cell_fields, FieldAssociation::Cell);
        ImGui::EndCombo();
    }
    if (color.active())
    {
        const float pad = ImGui::GetStyle().FramePadding.x;
        draw_association_marker(ImGui::GetWindowDrawList(),
                                ImVec2(preview_pos.x + pad, preview_pos.y + ImGui::GetStyle().FramePadding.y),
                                ImGui::GetTextLineHeight(), *color.association);
    }
    widgets::item_tooltip("Color by: solid color, block colors, point data (dot) or cell data (square)");

    if (!info)
    {
        return changed;
    }

    // --- Component ---
    if (info->components > 1)
    {
        ImGui::SameLine();
        ImGui::SetNextItemWidth(component_width);
        if (ImGui::BeginCombo("##component", component_label(color.component, info->components).c_str()))
        {
            for (int c = magnitude_component; c < int(info->components); ++c)
            {
                if (ImGui::Selectable(component_label(c, info->components).c_str(), color.component == c))
                {
                    obj.set_color_by(color.association, color.field, c);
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
        if (ImGui::BeginCombo("##complex", to_string(color.complex_part)))
        {
            for (ComplexPart p :
                 {ComplexPart::Magnitude, ComplexPart::Real, ComplexPart::Imaginary, ComplexPart::Phase})
            {
                if (ImGui::Selectable(to_string(p), color.complex_part == p))
                {
                    color.complex_part = p;
                    color.range = data_range(*obj.mesh, color);
                    changed = true;
                }
            }
            ImGui::EndCombo();
        }
    }
    return changed;
}

void draw_coloring_section(SceneObject& obj)
{
    ColorBy& color = obj.color;
    const FieldInfo* info =
        color.active() ? obj.info.find_field(*color.association == FieldAssociation::Point, color.field) : nullptr;
    const int extra_combos = info ? int(info->components > 1) + int(info->complex) : 0;
    const float avail = ImGui::GetContentRegionAvail().x;
    const float spacing = ImGui::GetStyle().ItemSpacing.x;
    const float comp_w =
        ImGui::CalcTextSize("Magnitude").x + ImGui::GetFrameHeight() + 2 * ImGui::GetStyle().FramePadding.x;
    const float field_w = std::max(avail - extra_combos * (comp_w + spacing), avail * 0.4f);
    draw_color_by_combos(obj, field_w, comp_w);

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

    if (!color.active())
    {
        return;
    }

    // --- Color map (with gradient previews) ---
    const auto presets = color_map_presets();
    color.color_map = std::min(color.color_map, presets.size() - 1);
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::BeginCombo("##color_map", presets[color.color_map].name.c_str()))
    {
        const float h = ImGui::GetTextLineHeight();
        const float grad_w = 6.0f * h;
        for (size_t i = 0; i < presets.size(); ++i)
        {
            const ImVec2 pos = ImGui::GetCursorScreenPos();
            const float w = ImGui::GetContentRegionAvail().x;
            ImGui::PushID(int(i));
            if (ImGui::Selectable(presets[i].name.c_str(), i == color.color_map))
            {
                color.color_map = i;
            }
            ImGui::PopID();
            draw_color_map_gradient(ImGui::GetWindowDrawList(), ImVec2(pos.x + w - grad_w, pos.y + 2.0f),
                                    ImVec2(pos.x + w, pos.y + h - 2.0f), presets[i], false);
        }
        ImGui::EndCombo();
    }
    {
        const ImVec2 pos = ImGui::GetCursorScreenPos();
        const float w = ImGui::GetContentRegionAvail().x, h = ImGui::GetTextLineHeight() * 0.6f;
        draw_color_map_gradient(ImGui::GetWindowDrawList(), pos, ImVec2(pos.x + w, pos.y + h), presets[color.color_map],
                                false);
        ImGui::Dummy(ImVec2(w, h));
    }

    // --- Range ---
    double lo = color.range.valid() ? color.range.min : 0.0, hi = color.range.valid() ? color.range.max : 1.0;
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
        color.range.min = lo;
        color.range.max = hi;
    }
    ImGui::SameLine();
    if (ImGui::Button("Rescale"))
    {
        color.range = data_range(*obj.mesh, color);
    }
    widgets::item_tooltip("Rescale the range to the data range");

    ImGui::Checkbox("Show legend", &color.show_legend);
}

void draw_color_legends(const Scene& scene, ImVec2 view_min, ImVec2 view_max)
{
    const float scale = ImGui::GetFontSize() / 13.0f;
    const float line = ImGui::GetTextLineHeight();
    const float bar_w = 12.0f * scale;
    const float margin = 10.0f * scale;
    const auto presets = color_map_presets();
    ImDrawList* dl = ImGui::GetWindowDrawList();

    auto shown = [](const SceneObject& obj) { return obj.visible && obj.color.active() && obj.color.show_legend; };
    const auto count = std::count_if(scene.objects().begin(), scene.objects().end(),
                                     [&](const auto& o) { return shown(*o); });
    // Legends stack upwards at the right edge (shorter bars when there are several), then in
    // further columns to the left when the height runs out.
    const float view_h = view_max.y - view_min.y;
    const float per_legend = view_h * 0.7f / float(std::max<ptrdiff_t>(count, 1));
    const float bar_h = std::clamp(std::min(view_h * 0.35f, per_legend - 2.0f * line - 3.0f * margin), 40.0f * scale,
                                   220.0f * scale);

    float right = view_max.x - margin;
    const float bottom = view_max.y - margin - line * 1.6f; // above the status line
    float column_bottom = bottom;
    float column_left = right;
    for (const auto& obj_ptr : scene.objects())
    {
        const SceneObject& obj = *obj_ptr;
        const ColorBy& c = obj.color;
        if (!shown(obj))
        {
            continue;
        }
        const FieldInfo* info = obj.info.find_field(*c.association == FieldAssociation::Point, c.field);
        const ColorMap& map = presets[std::min(c.color_map, presets.size() - 1)];
        const double lo = c.range.valid() ? c.range.min : 0.0, hi = c.range.valid() ? c.range.max : 1.0;

        // Labels: 5 ticks from max (top) to min (bottom).
        constexpr int ticks = 5;
        std::string labels[ticks];
        float label_w = 0.0f;
        for (int i = 0; i < ticks; ++i)
        {
            labels[i] = format_value(hi - (hi - lo) * double(i) / (ticks - 1));
            label_w = std::max(label_w, ImGui::CalcTextSize(labels[i].c_str()).x);
        }
        const std::string title = info ? color_by_title(c, info->components, info->complex) : c.field;
        const ImVec2 title_size = ImGui::CalcTextSize(title.c_str());
        const bool has_nan = info && (info->ranges.magnitude.non_finite > 0);

        const float content_w = std::max(bar_w + 6.0f * scale + label_w, title_size.x);
        const float nan_h = has_nan ? line * 1.3f : 0.0f;
        const float box_h = bar_h + title_size.y + nan_h + 2.5f * margin;
        if (column_bottom - box_h < view_min.y + margin && column_bottom < bottom)
        {
            right = column_left - margin; // next column
            column_left = right;
            column_bottom = bottom;
        }
        const ImVec2 box_max(right, column_bottom);
        const ImVec2 box_min(right - content_w - 2 * margin, column_bottom - box_h);
        if (box_min.x < view_min.x || box_min.y < view_min.y)
        {
            break; // no room for more legends
        }
        column_bottom = box_min.y - margin;
        column_left = std::min(column_left, box_min.x);
        dl->AddRectFilled(box_min, box_max, IM_COL32(0, 0, 0, 140), 4.0f * scale);

        const ImVec2 title_pos(box_min.x + margin, box_min.y + margin * 0.75f);
        dl->AddText(title_pos, IM_COL32(235, 235, 235, 255), title.c_str());

        const ImVec2 bar_min(box_min.x + margin, title_pos.y + title_size.y + margin * 0.75f);
        const ImVec2 bar_max(bar_min.x + bar_w, bar_min.y + bar_h);
        draw_color_map_gradient(dl, bar_min, bar_max, map, true);
        dl->AddRect(bar_min, bar_max, IM_COL32(200, 200, 200, 160));
        for (int i = 0; i < ticks; ++i)
        {
            const float y = bar_min.y + bar_h * float(i) / (ticks - 1);
            dl->AddLine(ImVec2(bar_max.x, y), ImVec2(bar_max.x + 4.0f * scale, y), IM_COL32(220, 220, 220, 255));
            dl->AddText(ImVec2(bar_max.x + 6.0f * scale, y - line * 0.5f), IM_COL32(220, 220, 220, 255),
                        labels[i].c_str());
        }
        if (has_nan)
        {
            const ImVec2 nan_min(bar_min.x, bar_max.y + line * 0.4f);
            const ImVec2 nan_max(bar_max.x, nan_min.y + line * 0.8f);
            const Rgb n = map.nan_color;
            dl->AddRectFilled(nan_min, nan_max, ImGui::ColorConvertFloat4ToU32(ImVec4(n[0], n[1], n[2], 1.0f)));
            dl->AddText(ImVec2(bar_max.x + 6.0f * scale, nan_min.y + line * 0.4f - line * 0.5f),
                        IM_COL32(220, 220, 220, 255), "NaN");
        }
    }
}

} // namespace mesh_tools::viewer

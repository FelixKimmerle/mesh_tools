#include "viewport_panel.hpp"

#include "color_legend.hpp"
#include "coloring_ui.hpp"
#include "imgui_layer.hpp"
#include "panel_names.hpp"
#include "render/camera.hpp"
#include "render/render_settings.hpp"
#include "render/stereo_picture.hpp"
#include "render/view.hpp"
#include "render/viewport_renderer.hpp"
#include "scene/scene.hpp"
#include "settings_panel.hpp"
#include "theme.hpp"
#include "widgets.hpp"

#include <imgui.h>
#include <imgui_internal.h>

#include <algorithm>
#include <cstring>
#include <array>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <format>
#include <optional>
#include <vector>

namespace mesh_tools::viewer
{

namespace
{

// The area of the orientation triad in the top right corner of the view: the toolbar and the time
// bar wrap before it, legends over the view stay below it.
struct TriadBox
{
    ImVec2 center;
    float radius, knob, margin;
    float left() const
    {
        return center.x - radius - knob - margin;
    }
    float bottom() const
    {
        return center.y + radius + knob + margin;
    }
};

TriadBox triad_box(ImVec2 view_min, ImVec2 view_max)
{
    const float scale = ImGui::GetFontSize() / 13.0f;
    const float radius = 38.0f * scale; // axis length in pixels
    const float knob = 8.0f * scale;    // label circle radius
    const float margin = 10.0f * scale;
    return {ImVec2(view_max.x - radius - knob - margin, view_min.y + radius + knob + margin), radius, knob, margin};
}

// A row of overlay widgets that wraps before `max_x`: next(w) puts the next item (about `w` wide)
// on the same line when it fits, else on the next line (at the start of the enclosing group).
struct WrappingRow
{
    float max_x;
    bool first = true;
    void next(float w, float spacing = -1.0f)
    {
        const float sp = spacing < 0.0f ? ImGui::GetStyle().ItemSpacing.x : spacing;
        if (!first && ImGui::GetItemRectMax().x + sp + w <= max_x)
        {
            ImGui::SameLine(0.0f, sp);
        }
        first = false;
    }
};

// Width of a (small) button with this label (the part before "##").
float button_width(const char* label)
{
    const char* end = std::strstr(label, "##");
    return ImGui::CalcTextSize(label, end).x + 2.0f * ImGui::GetStyle().FramePadding.x;
}

// Orientation triad in the top right corner. Clicking an axis turns the camera
// to look along it. Returns true while the mouse is over the triad.
bool draw_axis_triad(Camera& camera, ImVec2 view_min, ImVec2 view_max)
{
    const TriadBox box = triad_box(view_min, view_max);
    const float radius = box.radius, knob = box.knob;
    const ImVec2 center = box.center;
    const float scale = ImGui::GetFontSize() / 13.0f;

    struct Axis
    {
        Eigen::Vector3f dir;
        ImU32 color;
        const char* label;
        bool positive;
    };
    const ImU32 red = IM_COL32(230, 70, 70, 255), green = IM_COL32(110, 200, 70, 255),
                blue = IM_COL32(70, 140, 240, 255);
    std::array<Axis, 6> axes = {{{{1, 0, 0}, red, "X", true},
                                 {{0, 1, 0}, green, "Y", true},
                                 {{0, 0, 1}, blue, "Z", true},
                                 {{-1, 0, 0}, red, "-X", false},
                                 {{0, -1, 0}, green, "-Y", false},
                                 {{0, 0, -1}, blue, "-Z", false}}};

    const Eigen::Vector3f right = camera.right(), up = camera.up(), fwd = camera.forward();
    auto screen_of = [&](const Eigen::Vector3f& d) {
        return ImVec2(center.x + d.dot(right) * radius, center.y - d.dot(up) * radius);
    };
    // Draw far axes first so near ones overlap them.
    std::sort(axes.begin(), axes.end(), [&](const Axis& a, const Axis& b) { return a.dir.dot(fwd) > b.dir.dot(fwd); });

    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddCircleFilled(center, radius + knob + 4.0f * scale, IM_COL32(0, 0, 0, 90));

    const ImVec2 mouse = ImGui::GetIO().MousePos;
    const Axis* hovered = nullptr;
    for (const auto& a : axes)
    {
        const ImVec2 p = screen_of(a.dir);
        if ((mouse.x - p.x) * (mouse.x - p.x) + (mouse.y - p.y) * (mouse.y - p.y) <= knob * knob)
        {
            hovered = &a; // last (= nearest) wins
        }
    }

    for (const auto& a : axes)
    {
        const ImVec2 p = screen_of(a.dir);
        const bool hot = hovered == &a;
        if (a.positive)
        {
            dl->AddLine(center, p, a.color, 2.0f * scale);
            dl->AddCircleFilled(p, knob, hot ? IM_COL32_WHITE : a.color);
            const ImVec2 ts = ImGui::CalcTextSize(a.label);
            dl->AddText(ImVec2(p.x - ts.x * 0.5f, p.y - ts.y * 0.5f), IM_COL32(0, 0, 0, 255), a.label);
        }
        else
        {
            dl->AddCircleFilled(p, knob * 0.8f, hot ? IM_COL32(255, 255, 255, 120) : IM_COL32(0, 0, 0, 160));
            dl->AddCircle(p, knob * 0.8f, a.color, 0, 1.5f * scale);
        }
    }

    if (hovered)
    {
        ImGui::SetTooltip("View along %s%s", hovered->positive ? "-" : "+",
                          hovered->positive ? hovered->label : hovered->label + 1);
        if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && !camera.head)
        {
            // Clicking an axis brings it towards the viewer: look along its opposite.
            const Eigen::Vector3f dir = -hovered->dir;
            const Eigen::Vector3f up_hint =
                std::abs(dir.z()) > 0.9f ? Eigen::Vector3f::UnitY() : Eigen::Vector3f::UnitZ();
            camera.look_along(dir, up_hint);
        }
    }
    const float dx = mouse.x - center.x, dy = mouse.y - center.y;
    const float r = radius + knob + 4.0f * scale;
    return dx * dx + dy * dy <= r * r;
}

// Id label colors per entity kind: nodes yellow, edges green, faces cyan, elements warm orange.
ImU32 label_color(proc::EntityKind kind, float alpha)
{
    ImVec4 c = kind == proc::EntityKind::Node   ? alert_color()
               : kind == proc::EntityKind::Edge ? value_color()
               : kind == proc::EntityKind::Face ? action_color()
                                                : ImVec4(1.0f, 0.68f, 0.28f, 1.0f);
    c.w *= alpha;
    return ImGui::ColorConvertFloat4ToU32(c);
}

ImU32 dark(float alpha)
{
    return IM_COL32(8, 8, 8, int(225.0f * alpha));
}

ImVec2 to_imvec(ImVec2 origin, const Eigen::Vector2f& p)
{
    return ImVec2(origin.x + p.x(), origin.y + p.y());
}

// Text centered on `center` (pixel aligned, the label font is a pixel font).
void centered_text(ImDrawList* dl, const IdLabel& label, ImVec2 center, ImU32 color)
{
    const ImVec2 pos(std::round(center.x - 0.5f * label.text_size.x()),
                     std::round(center.y - 0.5f * label.text_size.y()));
    const int first = dl->VtxBuffer.Size;
    dl->AddText(ImGuiLayer::label_font(), label.font, pos, color, label.text.data());
    // Rotated text (edge labels along their edge): turn the glyph quads around the center.
    const float cs = label.axis.x(), sn = label.axis.y();
    if (sn != 0.0f)
    {
        for (int i = first; i < dl->VtxBuffer.Size; ++i)
        {
            ImVec2& v = dl->VtxBuffer[i].pos;
            const float x = v.x - center.x, y = v.y - center.y;
            v = ImVec2(center.x + x * cs - y * sn, center.y + x * sn + y * cs);
        }
    }
}

// Id labels as laid out by compute_id_labels(): every label sits on its entity.
// Surface / original entities get crisp borders; interior entities of a 3D element are softer.
void draw_id_labels(const IdLabelResult& labels, const IdLabelSettings& settings, ImVec2 view_min, ImVec2 view_max)
{
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->PushClipRect(view_min, view_max, true);
    // Hovered surface face or whole-element 3D wireframe (interior edges first, surface edges on top).
    for (const OverlayEdge& e : labels.hover_wireframe)
    {
        if (!e.surface)
        {
            dl->AddLine(to_imvec(view_min, e.a), to_imvec(view_min, e.b), IM_COL32(255, 175, 70, 145), 1.4f);
        }
    }
    for (const OverlayEdge& e : labels.hover_wireframe)
    {
        if (e.surface)
        {
            dl->AddLine(to_imvec(view_min, e.a), to_imvec(view_min, e.b), IM_COL32(90, 225, 255, 235), 2.2f);
        }
    }
    // Magnified copies of elements too small for their labels (the edge labels sit on them):
    // light lines with a dark halo, readable on any surface; interior edges fainter.
    for (const OverlayEdge& e : labels.magnified_edges)
    {
        const ImVec2 a = to_imvec(view_min, e.a), b = to_imvec(view_min, e.b);
        dl->AddLine(a, b, dark(e.surface ? 0.55f : 0.3f), 3.0f);
        dl->AddLine(a, b, e.surface ? IM_COL32(235, 235, 235, 215) : IM_COL32(235, 235, 235, 110),
                    e.surface ? 1.4f : 1.0f);
    }
    // Leader lines for radially fanned labels (drawn beneath all badges).
    for (const IdLabel& label : labels.labels)
    {
        if (label.has_leader)
        {
            const ImVec2 a = to_imvec(view_min, label.anchor);
            const ImVec2 c = to_imvec(view_min, label.center);
            const ImU32 col = label_color(label.kind, 0.85f * label.alpha);
            dl->AddLine(a, c, dark(0.75f * label.alpha), 2.6f);
            dl->AddLine(a, c, col, 1.2f);
            dl->AddCircleFilled(a, 2.8f, col);
        }
    }
    // Lowest priority first, so highest-priority labels end up on top.
    for (auto it = labels.labels.rbegin(); it != labels.labels.rend(); ++it)
    {
        const IdLabel& label = *it;
        const ImVec2 c = to_imvec(view_min, label.center);
        const float frame = label.surface ? 1.0f : 0.55f;
        const float text_alpha = label.alpha;
        const float bg_alpha = label.surface ? 1.0f : 0.88f;
        switch (label.kind)
        {
        case proc::EntityKind::Node:
            dl->AddCircleFilled(c, label.radius, label_color(label.kind, label.surface ? 1.0f : 0.75f));
            dl->AddCircle(c, label.radius, dark(0.9f), 0, label.surface ? 1.4f : 0.9f);
            centered_text(dl, label, c, dark(1.0f));
            break;
        case proc::EntityKind::Edge: {
            if (label.has_tips)
            {
                for (const auto& t : label.tips)
                {
                    dl->AddTriangleFilled(to_imvec(view_min, t[0]), to_imvec(view_min, t[1]), to_imvec(view_min, t[2]),
                                          label_color(label.kind, 0.7f * frame * bg_alpha));
                }
            }
            ImVec2 box[4];
            for (int k = 0; k < 4; ++k)
            {
                box[k] = to_imvec(view_min, label.box[k]);
            }
            dl->AddQuadFilled(box[0], box[1], box[2], box[3], dark(bg_alpha));
            dl->AddQuad(box[0], box[1], box[2], box[3], label_color(label.kind, frame * bg_alpha),
                        label.surface ? 1.2f : 0.8f);
            centered_text(dl, label, c, label_color(label.kind, text_alpha));
            break;
        }
        case proc::EntityKind::Face: {
            const ImVec2 b0(c.x - label.half_box.x(), c.y - label.half_box.y());
            const ImVec2 b1(c.x + label.half_box.x(), c.y + label.half_box.y());
            dl->AddRectFilled(b0, b1, dark(0.82f * bg_alpha), 3.0f); // always a dark box: readable on any surface
            dl->AddRect(b0, b1, label_color(label.kind, frame * bg_alpha), 3.0f, 0, label.surface ? 1.2f : 0.8f);
            centered_text(dl, label, c, label_color(label.kind, text_alpha));
            break;
        }
        case proc::EntityKind::Element: {
            const ImVec2 b0(c.x - label.half_box.x(), c.y - label.half_box.y());
            const ImVec2 b1(c.x + label.half_box.x(), c.y + label.half_box.y());
            dl->AddRectFilled(b0, b1, dark(0.9f * bg_alpha), 4.0f);
            dl->AddRect(b0, b1, label_color(label.kind, bg_alpha), 4.0f, 0, 1.6f);
            centered_text(dl, label, c, label_color(label.kind, text_alpha));
            break;
        }
        }
    }
    dl->PopClipRect();
}

// Compact bottom-left readout card distinguishing the hit surface face from the full 3D element.
void draw_inspect_card(const InspectInfo& info, ImVec2 view_min, ImVec2 view_max, bool has_jobs)
{
    const float line = ImGui::GetTextLineHeight();
    const float pad = 8.0f;
    struct Row
    {
        const std::string* text;
        ImU32 color;
    };
    std::vector<Row> rows;
    if (!info.title.empty())
    {
        rows.push_back({&info.title, IM_COL32(255, 190, 95, 255)});
    }
    if (!info.surface_face.empty())
    {
        rows.push_back({&info.surface_face, ImGui::ColorConvertFloat4ToU32(action_color())});
    }
    if (!info.faces_line.empty())
    {
        rows.push_back({&info.faces_line, IM_COL32(215, 235, 245, 255)});
    }
    if (!info.edges_line.empty())
    {
        rows.push_back({&info.edges_line, ImGui::ColorConvertFloat4ToU32(value_color())});
    }
    if (!info.nodes_line.empty())
    {
        rows.push_back({&info.nodes_line, ImGui::ColorConvertFloat4ToU32(alert_color())});
    }
    if (rows.empty())
    {
        return;
    }

    float max_w = 0.0f;
    for (const Row& r : rows)
    {
        max_w = std::max(max_w, ImGui::CalcTextSize(r.text->c_str()).x);
    }
    const float card_h = pad * 2.0f + float(rows.size()) * (line + 2.0f) - 2.0f;
    const float card_w = max_w + pad * 2.0f;
    const float bottom = view_max.y - line - (has_jobs ? 56.0f : 14.0f);
    const ImVec2 b0(view_min.x + 8.0f, bottom - card_h);
    const ImVec2 b1(b0.x + card_w, bottom);

    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(b0, b1, IM_COL32(10, 12, 16, 205), 5.0f);
    dl->AddRect(b0, b1, IM_COL32(110, 130, 150, 140), 5.0f, 0, 1.0f);
    float y = b0.y + pad;
    for (const Row& r : rows)
    {
        dl->AddText(ImVec2(b0.x + pad, y), r.color, r.text->c_str());
        y += line + 2.0f;
    }
}

// Colors drawn since `first` as they are in a picture for both eyes that see the same (gray stays gray).
void mix_colors(ImDrawList& drawn, int first, const stereo::Mix& mix)
{
    ImU32 before = 0, after = 0; // (neighbors mostly have the same color)
    for (int i = first; i < drawn.VtxBuffer.Size; ++i)
    {
        ImU32& color = drawn.VtxBuffer[i].col;
        if (i == first || color != before)
        {
            before = color;
            const ImVec4 c = ImGui::ColorConvertU32ToFloat4(color);
            const Eigen::Vector3f mixed = mix({c.x, c.y, c.z}, {c.x, c.y, c.z});
            after = ImGui::ColorConvertFloat4ToU32({mixed.x(), mixed.y(), mixed.z(), c.w});
        }
        color = after;
    }
}

// A toggle button of the toolbar (highlighted while on).
void toggle_button(const char* label, bool& value, const char* tooltip)
{
    const bool on = value;
    if (on)
    {
        ImGui::PushStyleColor(ImGuiCol_Button, toggle_on_color());
    }
    if (ImGui::SmallButton(label))
    {
        value = !value;
    }
    if (on)
    {
        ImGui::PopStyleColor();
    }
    widgets::item_tooltip(tooltip);
}

// Returns the bottom of the toolbar (it wraps before `max_x`, the triad).
float draw_toolbar(RenderSettings& settings, const ViewportPanelState& state, ImVec2 view_min, float max_x,
                   ViewportPanelResult& result)
{
    const ImGuiStyle& style = ImGui::GetStyle();
    const float em = ImGui::GetFontSize();
    ImGui::SetCursorScreenPos(ImVec2(view_min.x + style.WindowPadding.x + 4.0f, view_min.y + 4.0f));
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.0f, 0.0f, 0.0f, 0.55f));
    ImGui::BeginGroup();
    WrappingRow row{max_x};
    row.next(button_width("Explode"));
    const bool on = settings.explode.enabled;
    if (on)
    {
        ImGui::PushStyleColor(ImGuiCol_Button, toggle_on_color());
    }
    if (ImGui::SmallButton("Explode"))
    {
        settings.explode.toggle();
    }
    if (on)
    {
        ImGui::PopStyleColor();
    }
    widgets::item_tooltip("Toggle the exploded view (Shift+Space)");
    row.next(button_width("Parallax"));
    bool parallax = state.parallax;
    toggle_button("Parallax", parallax, "Look around the objects by moving your head: the camera follows your eyes (P)");
    result.toggle_parallax = result.toggle_parallax || parallax != state.parallax;
    row.next(button_width("Stereo"));
    bool stereo = state.stereo;
    toggle_button("Stereo", stereo, "In depth, for everybody with glasses with colored lenses (S)\nShift + mouse wheel: out of the display or into it");
    result.toggle_stereo = result.toggle_stereo || stereo != state.stereo;
    row.next(button_width("VR"));
    bool headset = state.headset;
    toggle_button("VR", headset, "Walk around the scene and move it with your hands, with a VR headset (V)");
    result.toggle_headset = result.toggle_headset || headset != state.headset;
    row.next(ImGui::CalcTextSize("IDs").x, style.ItemSpacing.x * 3.0f);
    ImGui::TextUnformatted("IDs");
    row.next(button_width("Nodes"));
    toggle_button("Nodes##ids", settings.labels.nodes, "Node ids (N)");
    row.next(button_width("Edges"));
    toggle_button("Edges##ids", settings.labels.edges, "Edge ids (E)");
    row.next(button_width("Faces"));
    toggle_button("Faces##ids", settings.labels.faces, "Face ids (G)");
    row.next(button_width("Cells"));
    toggle_button("Cells##ids", settings.labels.elements, "Element / cell ids (C)");
    if (settings.labels.any() && settings.labels.scope == IdLabelSettings::Scope::SelectionAndHover)
    {
        row.next(button_width("Hover: Element"));
        const bool whole = settings.labels.hover_target == IdLabelSettings::Target::WholeElement;
        if (whole)
        {
            ImGui::PushStyleColor(ImGuiCol_Button, toggle_on_color());
        }
        if (ImGui::SmallButton(whole ? "Hover: Element##ids_tgt" : "Hover: Face##ids_tgt"))
        {
            settings.labels.hover_target =
                whole ? IdLabelSettings::Target::SurfaceFace : IdLabelSettings::Target::WholeElement;
        }
        if (whole)
        {
            ImGui::PopStyleColor();
        }
        widgets::item_tooltip("Toggle whether hovering labels only the hit surface face (e.g. triangle)\n"
                              "or the entire 3D element (e.g. all faces/edges/nodes of a tetrahedron)");
    }

    // Coloring of the active object, like ParaView's "Active Variable Controls".
    row.next(14.0f * em, style.ItemSpacing.x * 3.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(style.FramePadding.x, 0.0f));
    ImGui::PushStyleColor(ImGuiCol_FrameBg, ImVec4(0.0f, 0.0f, 0.0f, 0.55f));
    if (state.active)
    {
        draw_color_by_combos(*state.active, state.view, 14.0f * em, 7.0f * em);
    }
    else
    {
        ImGui::BeginDisabled();
        ImGui::SetNextItemWidth(14.0f * em);
        if (ImGui::BeginCombo("##color_by_none", "Solid Color"))
        {
            ImGui::EndCombo();
        }
        ImGui::EndDisabled();
        widgets::item_tooltip("Select an object to color it by its data");
    }
    ImGui::PopStyleColor();
    ImGui::PopStyleVar();
    ImGui::EndGroup();
    ImGui::PopStyleColor();
    return ImGui::GetItemRectMax().y;
}

// What the transport bar and the playback keys act on: the shared timeline when it is on,
// else the time object's own steps (null: no multi-step object).
Transport* time_transport(const ViewportPanelState& state)
{
    if (!state.time_object || !state.time_object->has_time_series())
    {
        return nullptr;
    }
    if (state.timeline && state.timeline->sync && state.timeline->num_steps() > 1)
    {
        return state.timeline;
    }
    return &*state.time_object->time_series;
}

// Compact timeline transport bar below the top toolbar when a multi-step dataset is loaded.
// `ts` is the shared timeline or one object's steps; `lock` is the color range lock of the object
// the bar is shown for; `sync` switches between the two (null: no switch).
std::optional<size_t> draw_time_bar(Transport& ts, bool& lock, bool* sync, TimelineAxis axis, ImVec2 view_min,
                                    float top, float max_x)
{
    const size_t n = ts.num_steps();
    if (n < 2)
    {
        return std::nullopt;
    }
    std::optional<size_t> requested;

    const ImGuiStyle& style = ImGui::GetStyle();
    const float em = ImGui::GetFontSize();
    // below the toolbar (which may have wrapped), wrapping before the triad
    const ImVec2 pos(view_min.x + style.WindowPadding.x + 4.0f, top + style.ItemSpacing.y + 2.0f);
    WrappingRow row{max_x};

    ImGui::SetCursorScreenPos(pos);
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(style.FramePadding.x, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.0f, 0.0f, 0.0f, 0.58f));
    ImGui::PushStyleColor(ImGuiCol_FrameBg, ImVec4(0.0f, 0.0f, 0.0f, 0.58f));

    ImGui::BeginGroup();
    row.next(button_width("|<"));
    if (ImGui::SmallButton("|<##ts_first"))
    {
        ts.playing = false;
        requested = 0;
    }
    widgets::item_tooltip("First time step");
    row.next(button_width("<"));
    if (ImGui::SmallButton("<##ts_prev"))
    {
        ts.playing = false;
        requested = ts.prev_step();
    }
    widgets::item_tooltip("Previous time step (Left arrow / [)");
    row.next(button_width("Pause"));
    {
        const bool playing = ts.playing;
        if (playing)
        {
            ImGui::PushStyleColor(ImGuiCol_Button, toggle_on_color());
        }
        if (ImGui::SmallButton(playing ? "Pause##ts_play" : "Play##ts_play"))
        {
            ts.toggle_play();
        }
        if (playing)
        {
            ImGui::PopStyleColor();
        }
        widgets::item_tooltip("Play / pause time series (Space)");
    }
    row.next(button_width(">"));
    if (ImGui::SmallButton(">##ts_next"))
    {
        ts.playing = false;
        requested = ts.next_step();
    }
    widgets::item_tooltip("Next time step (Right arrow / ])");
    row.next(button_width(">|"));
    if (ImGui::SmallButton(">|##ts_last"))
    {
        ts.playing = false;
        requested = n - 1;
    }
    widgets::item_tooltip("Last time step");

    int step_1based = static_cast<int>(ts.current_step) + 1;
    // Fixed width (the step padded to the digits of the count, the value with a fixed number of
    // digits): the text does not jump while playing.
    const int digits = int(std::to_string(n).size());
    const double v = ts.current_time();
    std::string where;
    switch (axis)
    {
    case TimelineAxis::Phase:
        where = std::format("{:6.1f}°", 360.0 * v); // harmonic animations: the phase in the period
        break;
    case TimelineAxis::Progress:
        where = std::format("{:5.1f} %", 100.0 * v); // time series of different time ranges
        break;
    case TimelineAxis::Time:
        where = std::format("t = {:<10.4g}", v);
        break;
    }
    const std::string fmt = std::format("Step {:>{}}/{}  {}", step_1based, digits, n, where);
    // the slider as wide as its text, narrower when it only fits so (the text clips)
    const float slider_w = ImGui::CalcTextSize(fmt.c_str()).x + 2.0f * style.FramePadding.x + em;
    row.next(std::min(slider_w, 8.0f * em), style.ItemSpacing.x * 2.0f);
    ImGui::SetNextItemWidth(std::clamp(max_x - ImGui::GetCursorScreenPos().x, 8.0f * em, slider_w));
    if (ImGui::SliderInt("##ts_slider", &step_1based, 1, static_cast<int>(n), fmt.c_str()))
    {
        ts.playing = false;
        requested = static_cast<size_t>(std::clamp(step_1based - 1, 0, static_cast<int>(n - 1)));
    }
    widgets::item_tooltip("Scrub time step");

    row.next(button_width("Loop"), style.ItemSpacing.x * 2.0f);
    toggle_button("Loop##ts_loop", ts.loop, "Loop playback back to step 1 after the last step");
    row.next(4.0f * em + style.ItemInnerSpacing.x + ImGui::CalcTextSize("fps").x);
    ImGui::SetNextItemWidth(4.0f * em);
    if (ImGui::InputFloat("##ts_fps", &ts.fps, 0.0f, 0.0f, "%.4g"))
    {
        ts.fps = std::max(ts.fps, 0.1f);
    }
    widgets::item_tooltip("Playback speed in steps per second (at most one step per frame)");
    ImGui::SameLine(0.0f, style.ItemInnerSpacing.x);
    ImGui::TextUnformatted("fps");
    row.next(button_width("Lock range"));
    toggle_button("Lock range##ts_lock", lock,
                  "Lock the color bar to the global min/max across all steps (or full harmonic cycle)");
    if (sync)
    {
        row.next(button_width("Sync"));
        toggle_button("Sync##ts_sync", *sync,
                      "One timeline for all time series, playing together (by time, by phase, or from "
                      "first to last step). Off: every object has its own player, for the selected object");
    }
    ImGui::EndGroup();

    ImGui::PopStyleColor(2);
    ImGui::PopStyleVar();
    return requested;
}

// Progress bars of the background jobs, stacked above the status line.
void draw_jobs(ImVec2 view_min, ImVec2 view_max, const ViewportPanelState& state)
{
    if (state.jobs.empty())
    {
        return;
    }
    const float width = std::min(28.0f * ImGui::GetFontSize(), (view_max.x - view_min.x) * 0.6f);
    const float row = ImGui::GetFrameHeightWithSpacing();
    float y = view_max.y - ImGui::GetTextLineHeight() - 12.0f - row * float(state.jobs.size());
    ImGui::PushStyleColor(ImGuiCol_FrameBg, ImVec4(0.0f, 0.0f, 0.0f, 0.65f));
    ImGui::PushStyleColor(ImGuiCol_PlotHistogram, ImVec4(0.0f, 0.42f, 0.45f, 1.0f));
    for (const auto& job : state.jobs)
    {
        ImGui::SetCursorScreenPos(ImVec2(view_min.x + 8.0f, y));
        widgets::job_progress_bar(job.name, job.stage, job.fraction, width);
        y += row;
    }
    ImGui::PopStyleColor(2);
}

void draw_status(ImVec2 view_min, ImVec2 view_max, const ViewportPanelState& state)
{
    const ImGuiIO& io = ImGui::GetIO();
    char labels[64] = "";
    if (state.labels && !state.labels->labels.empty())
    {
        std::snprintf(labels, sizeof(labels), "  |  %zu ids %.2f ms", state.labels->labels.size(),
                      state.labels->milliseconds);
    }
    else if (state.labels && state.labels->waiting_for_topology)
    {
        std::snprintf(labels, sizeof(labels), "  |  ids: building topology ...");
    }
    const float frame_ms = io.Framerate > 0.0f ? 1000.0f / io.Framerate : 0.0f;
    char text[160];
    if (state.frame_rate)
    {
        std::snprintf(text, sizeof(text), "%.0f FPS  %.2f ms%s%s", io.Framerate, frame_ms, labels,
                      state.busy ? "  |  working ..." : "");
    }
    else if (labels[0] != '\0')
    {
        std::snprintf(text, sizeof(text), "%s", labels + 5); // without the leading "  |  "
    }
    else
    {
        return;
    }
    const ImVec2 size = ImGui::CalcTextSize(text);
    const ImVec2 pos(view_min.x + 8.0f, view_max.y - size.y - 6.0f);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(ImVec2(pos.x - 4, pos.y - 2), ImVec2(pos.x + size.x + 4, pos.y + size.y + 2),
                      IM_COL32(0, 0, 0, 120));
    dl->AddText(pos, ImGui::GetColorU32(ImGuiCol_TextDisabled), text);
}

void draw_caption(const std::string& text, ImVec2 view_min, ImVec2 view_max)
{
    if (text.empty())
    {
        return;
    }
    const ImVec2 size = ImGui::CalcTextSize(text.c_str());
    const ImVec2 pos(0.5f * (view_min.x + view_max.x - size.x), view_max.y - size.y - 10.0f);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(ImVec2(pos.x - 10.0f, pos.y - 4.0f), ImVec2(pos.x + size.x + 10.0f, pos.y + size.y + 4.0f),
                      IM_COL32(0, 0, 0, 150), 4.0f);
    dl->AddText(pos, IM_COL32(225, 230, 235, 255), text.c_str());
}

// Two pictures side by side, as large as they fit.
void draw_pictures(const std::array<ImTextureID, 2>& pictures, float aspect, ImVec2 part, ImVec2 view_min,
                   ImVec2 view_max)
{
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(view_min, view_max, IM_COL32(0, 0, 0, 255));
    constexpr float gap = 4.0f;
    const float height = std::min(view_max.y - view_min.y, 0.5f * (view_max.x - view_min.x - gap) / aspect);
    const float width = height * aspect;
    const float x = 0.5f * (view_min.x + view_max.x), y = 0.5f * (view_min.y + view_max.y - height);
    dl->AddImage(pictures[0], ImVec2(x - 0.5f * gap - width, y), ImVec2(x - 0.5f * gap, y + height), ImVec2(0.0f, 0.0f),
                 part);
    dl->AddImage(pictures[1], ImVec2(x + 0.5f * gap, y), ImVec2(x + 0.5f * gap + width, y + height), ImVec2(0.0f, 0.0f),
                 part);
}

bool shows_view(const ViewportPanelState& state) // and not something else in its place
{
    return !state.pictures[0] && !state.resting && !state.other_picture;
}

struct ViewportInputState
{
    bool released = false;
    bool hovered = false;
    bool active = false;
};

ViewportInputState handle_viewport_input(Camera& camera, RenderSettings& settings, const ViewportPanelState& state,
                                         ImVec2 size, ViewportPanelResult& result)
{
    // Input surface for the camera. Overlay widgets submitted afterwards win the hover.
    ImGui::SetNextItemAllowOverlap();
    ViewportInputState input;
    input.released = ImGui::InvisibleButton(
        "##viewport_input", size,
        ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight | ImGuiButtonFlags_MouseButtonMiddle);
    input.hovered = ImGui::IsItemHovered();
    input.active = ImGui::IsItemActive();

    const ImGuiIO& io = ImGui::GetIO();
    const bool own_camera = !camera.head && shows_view(state); // else somebody's head is the camera
    if (input.hovered && io.MouseWheel != 0.0f)
    {
        if (io.KeyShift && (state.parallax || state.stereo))
        {
            result.moved_out = io.MouseWheel;
        }
        else if (own_camera)
        {
            camera.zoom(io.MouseWheel);
        }
    }
    // left drag rotates, middle drag pans, right click selects (handled after overlays)
    if (own_camera && input.active && ImGui::IsMouseDragging(ImGuiMouseButton_Left))
    {
        camera.orbit(io.MouseDelta.x, io.MouseDelta.y);
    }
    if (own_camera && input.active && ImGui::IsMouseDragging(ImGuiMouseButton_Middle))
    {
        camera.pan(io.MouseDelta.x, io.MouseDelta.y, size.y);
    }

    const bool keys = (input.hovered || ImGui::IsWindowFocused()) && !io.WantTextInput && !io.KeyCtrl;
    result.key = widgets::panel_key(input.hovered || ImGui::IsWindowFocused());
    if (keys && ImGui::IsKeyPressed(ImGuiKey_T, false))
    {
        camera.set_view(ViewPreset::Isometric);
    }
    if (keys && ImGui::IsKeyPressed(ImGuiKey_N, false))
    {
        if (io.KeyShift)
            settings.show_nodes = !settings.show_nodes;
        else
            settings.labels.nodes = !settings.labels.nodes;
    }
    if (keys && ImGui::IsKeyPressed(ImGuiKey_E, false))
    {
        if (io.KeyShift)
            settings.show_edges = !settings.show_edges;
        else
            settings.labels.edges = !settings.labels.edges;
    }
    if (keys && ImGui::IsKeyPressed(ImGuiKey_G, false))
    {
        if (io.KeyShift)
            settings.show_surface = !settings.show_surface;
        else
            settings.labels.faces = !settings.labels.faces;
    }
    if (keys && !io.KeyShift && ImGui::IsKeyPressed(ImGuiKey_C, false))
    {
        settings.labels.elements = !settings.labels.elements;
    }

    // Time-series playback shortcuts: Space play/pause, Left/Right or [/] step.
    if (Transport* transport = time_transport(state); keys && transport)
    {
        auto& ts = *transport;
        const ObjectId target = transport == state.timeline ? ObjectId{0} : state.time_object->id;
        // Claim the keys for the viewport so ImGui's keyboard navigation does not also move
        // the focus (arrows) or press the focused widget (unmodified Space). Leave Shift+Space
        // (Explode) and Ctrl+Space (Quick Launch) to global shortcuts.
        const bool plain_space = !io.KeyShift && !io.KeyCtrl && !io.KeyAlt;
        const ImGuiID keys_owner = ImGui::GetID("##time_series_keys");
        for (const ImGuiKey key : {ImGuiKey_LeftArrow, ImGuiKey_RightArrow})
        {
            ImGui::SetKeyOwner(key, keys_owner);
        }
        if (plain_space)
        {
            ImGui::SetKeyOwner(ImGuiKey_Space, keys_owner);
            if (ImGui::IsKeyPressed(ImGuiKey_Space, false))
            {
                ts.toggle_play();
            }
        }
        if (ImGui::IsKeyPressed(ImGuiKey_LeftArrow, true) || ImGui::IsKeyPressed(ImGuiKey_LeftBracket, true))
        {
            ts.playing = false;
            result.set_time_step = {target, ts.prev_step()};
        }
        if (ImGui::IsKeyPressed(ImGuiKey_RightArrow, true) || ImGui::IsKeyPressed(ImGuiKey_RightBracket, true))
        {
            ts.playing = false;
            result.set_time_step = {target, ts.next_step()};
        }
    }
    return input;
}

// Draws labels, legends, toolbar, time bar, triad, reduced-UI toggle, status and jobs.
// Returns true if the mouse is over the orientation triad.
bool draw_viewport_overlays(Camera& camera, RenderSettings& settings, const ViewportPanelState& state,
                            const View& shown, ImVec2 view_min, ImVec2 view_max, float strip,
                            ViewportPanelResult& result)
{
    if (state.labels && shows_view(state))
    {
        draw_id_labels(*state.labels, settings.labels, view_min, view_max);
        if (state.labels->inspect)
        {
            draw_inspect_card(*state.labels->inspect, view_min, view_max, !state.jobs.empty());
        }
    }
    const TriadBox triad = triad_box(view_min, view_max);
    const int first = ImGui::GetWindowDrawList()->VtxBuffer.Size;
    if (state.scene && is_overlay_legend(settings.legend))
    {
        // stacked up from the bottom right, at most up to the triad
        draw_color_legends(*state.scene, shown, ImVec2(view_min.x, triad.bottom()), view_max, /*overlay=*/true);
    }
    else if (state.scene && strip > 0.0f)
    {
        draw_color_legends(*state.scene, shown, ImVec2(view_max.x, view_min.y),
                           ImVec2(view_max.x + strip, view_max.y), /*overlay=*/false);
    }
    if (state.glasses)
    {
        mix_colors(*ImGui::GetWindowDrawList(), first, *state.glasses);
    }
    const float max_x = triad.left() - ImGui::GetStyle().ItemSpacing.x;
    const float toolbar_bottom = draw_toolbar(settings, state, view_min, max_x, result);
    if (Transport* transport = time_transport(state))
    {
        Timeline* timeline = state.timeline;
        // a single object's player: its own times (harmonic: phases)
        const TimelineAxis axis = transport == timeline                      ? timeline->axis
                                  : state.time_object->time_series->harmonic ? TimelineAxis::Phase
                                                                             : TimelineAxis::Time;
        bool lock = state.time_object->time_series->lock_color_range;
        if (auto req = draw_time_bar(*transport, lock, timeline ? &timeline->sync : nullptr, axis, view_min,
                                     toolbar_bottom, max_x))
        {
            result.set_time_step = {transport == timeline ? ObjectId{0} : state.time_object->id, *req};
        }
        if (lock != state.time_object->time_series->lock_color_range)
        {
            result.set_lock_range = {state.time_object->id, lock};
        }
    }
    const bool over_triad = shows_view(state) && draw_axis_triad(camera, view_min, view_max);
    if (state.reduced_ui)
    {
        // Bottom right of the view: toggle only-the-view <-> full app with a fixed-size Nerd Font
        // icon button (Codicons screen-full U+EB4C / screen-normal U+EB4D, in IoskeleyMonoNerdFontMono).
        constexpr const char* icon_expand = "\xee\xad\x8c##reduced_ui";   // U+EB4C cod-screen_full
        constexpr const char* icon_restore = "\xee\xad\x8d##reduced_ui";  // U+EB4D cod-screen_normal
        const char* label = *state.reduced_ui ? icon_restore : icon_expand;
        const float side = ImGui::GetTextLineHeight() + 8.0f;
        const ImVec2 button(side, side);
        ImGui::SetCursorScreenPos(ImVec2(view_max.x - 4.0f - button.x, view_max.y - 4.0f - button.y));
        ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(0.0f, 0.0f));
        if (ImGui::Button(label, button))
        {
            *state.reduced_ui = !*state.reduced_ui;
        }
        ImGui::PopStyleVar();
        widgets::item_tooltip(*state.reduced_ui ? "Show all panels: scene, properties, settings, log, menu (Ctrl+H)"
                                                : "Show only the 3D view (Ctrl+H)");
    }
    draw_caption(state.caption, view_min, view_max);
    draw_status(view_min, view_max, state);
    draw_jobs(view_min, view_max, state);
    return over_triad;
}

} // namespace

ViewportPanelResult draw_viewport_panel(ViewportRenderer& renderer, Camera& camera, RenderSettings& settings,
                                        const ViewportPanelState& state)
{
    ViewportPanelResult result;
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    ImGui::Begin(state.window_name ? state.window_name : panel_names::viewport, state.open);
    result.focused = ImGui::IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows);
    ImGui::PopStyleVar();

    // What this view shows (legends): its View, or everything visible.
    static const View everything;
    const View* shown = state.view ? state.view : &everything;
    // The 3D view, and the legend strip beside it (LegendPlacement::Side).
    const ImVec2 panel = ImGui::GetContentRegionAvail();
    const float strip = settings.legend == LegendPlacement::Side && state.scene
                            ? std::min(color_legends_width(*state.scene, *shown, panel.y), panel.x * 0.5f)
                            : 0.0f;
    const ImVec2 size(panel.x - strip, panel.y);
    if (size.x > 1.0f && size.y > 1.0f)
    {
        // Render at full pixel resolution on HiDPI displays.
        const ImVec2 fb_scale = ImGui::GetIO().DisplayFramebufferScale;
        renderer.resize(static_cast<uint32_t>(size.x * fb_scale.x), static_cast<uint32_t>(size.y * fb_scale.y));
        if (state.stereo_picture)
        {
            state.stereo_picture->resize(renderer);
        }

        const ImVec2 view_min = ImGui::GetCursorScreenPos();
        const ImVec2 view_max(view_min.x + size.x, view_min.y + size.y);
        if (state.pictures[0])
        {
            draw_pictures(state.pictures, state.picture_aspect, state.picture_part, view_min, view_max);
        }
        else if (state.resting)
        {
            ImGui::GetWindowDrawList()->AddRectFilled(view_min, view_max, IM_COL32(0, 0, 0, 255));
        }
        else if (renderer.ready())
        {
            const bool stereo = state.stereo_picture && state.stereo_picture->ready();
            ImGui::GetWindowDrawList()->AddImage(stereo ? state.stereo_picture->texture_id() : renderer.texture_id(),
                                                 view_min, view_max);
        }

        const ViewportInputState input = handle_viewport_input(camera, settings, state, size, result);
        const bool over_triad =
            draw_viewport_overlays(camera, settings, state, *shown, view_min, view_max, strip, result);

        // Quiet centered Glasscockpit prompt when the scene is empty.
        if (state.scene && state.scene->objects().empty() && !state.busy)
        {
            const char* title = "NO MESH LOADED";
            const char* open_lbl = "Open...  (Ctrl+O)";
            const char* launch_lbl = "Quick Launch  (Ctrl+Space)";
            const char* drop_hint = "or drop a mesh file onto the window";

            const ImGuiStyle& st = ImGui::GetStyle();
            const float pad_x = st.FramePadding.x * 2.0f + 12.0f;
            const float w_open = ImGui::CalcTextSize(open_lbl).x + pad_x;
            const float w_launch = ImGui::CalcTextSize(launch_lbl).x + pad_x;
            const float btn_gap = 10.0f;
            const float row_w = w_open + btn_gap + w_launch;
            const float box_w = std::max({row_w, ImGui::CalcTextSize(title).x, ImGui::CalcTextSize(drop_hint).x});
            const float line_h = ImGui::GetTextLineHeightWithSpacing();
            const float btn_h = ImGui::GetFrameHeight();
            const float box_h = line_h + 6.0f + btn_h + 8.0f + line_h;

            const float cx = view_min.x + 0.5f * size.x;
            const float top_y = view_min.y + 0.5f * (size.y - box_h);

            ImGui::SetCursorScreenPos(ImVec2(cx - 0.5f * ImGui::CalcTextSize(title).x, top_y));
            ImGui::TextDisabled("%s", title);

            ImGui::SetCursorScreenPos(ImVec2(cx - 0.5f * row_w, top_y + line_h + 6.0f));
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.14f, 0.16f, 0.18f, 0.85f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.20f, 0.25f, 0.28f, 0.95f));
            ImGui::PushStyleColor(ImGuiCol_Border, ImVec4(0.30f, 0.36f, 0.40f, 0.80f));
            ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.0f);
            if (ImGui::Button(open_lbl, ImVec2(w_open, 0.0f)))
            {
                result.open_file = true;
            }
            ImGui::SameLine(0.0f, btn_gap);
            if (ImGui::Button(launch_lbl, ImVec2(w_launch, 0.0f)))
            {
                result.open_launcher = true;
            }
            ImGui::PopStyleVar();
            ImGui::PopStyleColor(3);

            ImGui::SetCursorScreenPos(
                ImVec2(cx - 0.5f * ImGui::CalcTextSize(drop_hint).x, top_y + line_h + 6.0f + btn_h + 8.0f));
            ImGui::TextDisabled("%s", drop_hint);
            (void)box_w;
        }

        result.view_size = {size.x, size.y};
        result.view_origin = {view_min.x, view_min.y};
        result.legend_strip = strip;
        const ImGuiIO& io = ImGui::GetIO();
        // The lens follows the mouse over the view, also while orbiting (item active).
        if ((input.hovered || input.active) && !over_triad && shows_view(state))
        {
            result.hover = Eigen::Vector2f(io.MousePos.x - view_min.x, io.MousePos.y - view_min.y);
        }

        // Right click (press + release without dragging) selects.
        constexpr float click_tolerance_px = 3.0f;
        if (input.released && ImGui::IsMouseReleased(ImGuiMouseButton_Right) && !over_triad &&
            io.MouseDragMaxDistanceSqr[ImGuiMouseButton_Right] <= click_tolerance_px * click_tolerance_px &&
            renderer.ready() && shows_view(state))
        {
            const Eigen::Vector2f target = renderer.size();
            ViewportClick click;
            click.viewport = target;
            // Panel coordinates -> target pixels (the target may be HiDPI scaled).
            click.pixel = {(io.MousePos.x - view_min.x) / size.x * target.x(),
                           (io.MousePos.y - view_min.y) / size.y * target.y()};
            click.modifiers.toggle = io.KeyShift;
            click.modifiers.up = io.KeyCtrl;
            click.modifiers.block = ImGui::IsKeyDown(ImGuiKey_B);
            result.click = click;
        }
    }

    ImGui::End();
    return result;
}

} // namespace mesh_tools::viewer

#include "viewport_panel.hpp"

#include "coloring_ui.hpp"
#include "imgui_layer.hpp"
#include "panel_names.hpp"
#include "render/camera.hpp"
#include "render/render_settings.hpp"
#include "render/viewport_renderer.hpp"
#include "scene/scene.hpp"
#include "settings_panel.hpp"
#include "theme.hpp"
#include "widgets.hpp"

#include <imgui.h>

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

namespace mesh_tools::viewer
{

namespace
{

// Orientation triad in the top right corner. Clicking an axis turns the camera
// to look along it. Returns true while the mouse is over the triad.
bool draw_axis_triad(Camera& camera, ImVec2 view_min, ImVec2 view_max)
{
    const float scale = ImGui::GetFontSize() / 13.0f;
    const float radius = 38.0f * scale; // axis length in pixels
    const float knob = 8.0f * scale;    // label circle radius
    const ImVec2 center(view_max.x - radius - knob - 10.0f * scale, view_min.y + radius + knob + 10.0f * scale);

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
            hovered = &a; // last (= nearest) wins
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
        if (ImGui::IsMouseClicked(ImGuiMouseButton_Left))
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

// Id label colors per entity kind, from the theme's accents: nodes yellow (like
// the node points), edges green, faces cyan.
ImU32 label_color(proc::EntityKind kind, float alpha)
{
    ImVec4 c = kind == proc::EntityKind::Node   ? alert_color()
               : kind == proc::EntityKind::Edge ? value_color()
                                                : action_color();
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
        for (int i = first; i < dl->VtxBuffer.Size; ++i)
        {
            ImVec2& v = dl->VtxBuffer[i].pos;
            const float x = v.x - center.x, y = v.y - center.y;
            v = ImVec2(center.x + x * cs - y * sn, center.y + x * sn + y * cs);
        }
}

// Id labels as laid out by compute_id_labels(): every label sits on its entity.
// Original entities (of the file) get a solid frame, induced ones a dimmer one.
void draw_id_labels(const IdLabelResult& labels, const IdLabelSettings& settings, ImVec2 view_min, ImVec2 view_max)
{
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->PushClipRect(view_min, view_max, true);
    // Pinned lenses: their center and border.
    for (const Eigen::Vector2f& pin : labels.pin_screen)
    {
        const ImVec2 c = to_imvec(view_min, pin);
        if (settings.scope == IdLabelSettings::Scope::Lens)
            dl->AddCircle(c, labels.radius, IM_COL32(255, 255, 255, 40), 0, 1.0f);
        dl->AddCircle(c, 5.0f, IM_COL32(255, 255, 255, 200), 0, 1.5f);
        dl->AddCircleFilled(c, 1.5f, IM_COL32(255, 255, 255, 200));
    }
    // Lowest priority first, so the labels at the lens centers end up on top.
    for (auto it = labels.labels.rbegin(); it != labels.labels.rend(); ++it)
    {
        const IdLabel& label = *it;
        const ImVec2 c = to_imvec(view_min, label.center);
        const float frame = label.original ? 1.0f : 0.45f;
        // Fading at the lens cutoff: the background goes first, the text stays readable
        // almost to the end (fading both alike leaves empty gray boxes).
        const float text_alpha = 1.0f - (1.0f - label.alpha) * (1.0f - label.alpha);
        const float bg_alpha = label.alpha * label.alpha;
        switch (label.kind)
        {
        case proc::EntityKind::Node:
            // The id inside the node circle: filled in the node color, dark text.
            dl->AddCircleFilled(c, label.radius, label_color(label.kind, bg_alpha));
            dl->AddCircle(c, label.radius, dark(0.8f * bg_alpha), 0, 1.0f);
            centered_text(dl, label, c, dark(text_alpha));
            break;
        case proc::EntityKind::Edge: {
            // Box between two triangles pointing along the edge (box and text rotated
            // along the edge, or aligned with the screen).
            for (const auto& t : label.tips)
                dl->AddTriangleFilled(to_imvec(view_min, t[0]), to_imvec(view_min, t[1]), to_imvec(view_min, t[2]),
                                      label_color(label.kind, 0.6f * frame * bg_alpha));
            ImVec2 box[4];
            for (int k = 0; k < 4; ++k)
                box[k] = to_imvec(view_min, label.box[k]);
            dl->AddQuadFilled(box[0], box[1], box[2], box[3], dark(bg_alpha));
            dl->AddQuad(box[0], box[1], box[2], box[3], label_color(label.kind, frame * bg_alpha), 1.0f);
            centered_text(dl, label, c, label_color(label.kind, text_alpha));
            break;
        }
        case proc::EntityKind::Face:
        case proc::EntityKind::Element: {
            if (settings.face_background || label.original)
            {
                const ImVec2 b0(c.x - label.half_box.x(), c.y - label.half_box.y());
                const ImVec2 b1(c.x + label.half_box.x(), c.y + label.half_box.y());
                if (settings.face_background)
                    dl->AddRectFilled(b0, b1, dark(0.8f * bg_alpha));
                if (label.original)
                    dl->AddRect(b0, b1, label_color(label.kind, bg_alpha), 0.0f, 0, 1.0f);
            }
            else
            {
                // No background: a dark outline keeps the text readable on any surface color.
                for (const ImVec2 d : {ImVec2(-1, 0), ImVec2(1, 0), ImVec2(0, -1), ImVec2(0, 1)})
                    centered_text(dl, label, ImVec2(c.x + d.x, c.y + d.y), dark(text_alpha));
            }
            centered_text(dl, label, c, label_color(label.kind, text_alpha));
            break;
        }
        }
    }
    dl->PopClipRect();
}

// A toggle button of the toolbar (highlighted while on).
void toggle_button(const char* label, bool& value, const char* tooltip)
{
    const bool on = value;
    if (on)
        ImGui::PushStyleColor(ImGuiCol_Button, toggle_on_color());
    if (ImGui::SmallButton(label))
        value = !value;
    if (on)
        ImGui::PopStyleColor();
    widgets::item_tooltip(tooltip);
}

void draw_toolbar(Camera& camera, RenderSettings& settings, SceneObject* active, ImVec2 view_min)
{
    const ImGuiStyle& style = ImGui::GetStyle();
    ImGui::SetCursorScreenPos(ImVec2(view_min.x + style.WindowPadding.x + 4.0f, view_min.y + 4.0f));
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.0f, 0.0f, 0.0f, 0.55f));
    ImGui::BeginGroup();
    draw_camera_preset_buttons(camera, true);
    ImGui::SameLine(0.0f, style.ItemSpacing.x * 3.0f);
    const bool on = settings.explode.enabled;
    if (on)
        ImGui::PushStyleColor(ImGuiCol_Button, toggle_on_color());
    if (ImGui::SmallButton("Explode"))
        settings.explode.toggle();
    if (on)
        ImGui::PopStyleColor();
    widgets::item_tooltip("Toggle the exploded view (Ctrl+Space)");
    ImGui::SameLine(0.0f, style.ItemSpacing.x * 3.0f);
    ImGui::TextUnformatted("IDs");
    ImGui::SameLine();
    toggle_button("Nodes##ids", settings.labels.nodes, "Node ids inside the node circles (N)");
    ImGui::SameLine();
    toggle_button("Edges##ids", settings.labels.edges,
                  "Edge ids at the edge midpoints, between triangles pointing along the edge (E)");
    ImGui::SameLine();
    toggle_button("Faces##ids", settings.labels.faces, "Face ids at the face centers (G)");

    // Coloring of the active object, like ParaView's "Active Variable Controls".
    ImGui::SameLine(0.0f, style.ItemSpacing.x * 3.0f);
    const float em = ImGui::GetFontSize();
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(style.FramePadding.x, 0.0f));
    ImGui::PushStyleColor(ImGuiCol_FrameBg, ImVec4(0.0f, 0.0f, 0.0f, 0.55f));
    if (active)
        draw_color_by_combos(*active, 14.0f * em, 7.0f * em);
    else
    {
        ImGui::BeginDisabled();
        ImGui::SetNextItemWidth(14.0f * em);
        if (ImGui::BeginCombo("##color_by_none", "Solid Color"))
            ImGui::EndCombo();
        ImGui::EndDisabled();
        widgets::item_tooltip("Select an object to color it by its data");
    }
    ImGui::PopStyleColor();
    ImGui::PopStyleVar();
    ImGui::EndGroup();
    ImGui::PopStyleColor();
}

// Progress bars of the background jobs, stacked above the status line.
void draw_jobs(ImVec2 view_min, ImVec2 view_max, const ViewportPanelState& state)
{
    if (state.jobs.empty())
        return;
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
        std::snprintf(labels, sizeof(labels), "  |  %zu ids %.2f ms", state.labels->labels.size(),
                      state.labels->milliseconds);
    else if (state.labels && state.labels->waiting_for_topology)
        std::snprintf(labels, sizeof(labels), "  |  ids: building topology ...");
    char text[160];
    std::snprintf(text, sizeof(text), "%.0f FPS  %.2f ms%s%s", io.Framerate, 1000.0f / io.Framerate, labels,
                  state.busy ? "  |  working ..." : "");
    const ImVec2 size = ImGui::CalcTextSize(text);
    const ImVec2 pos(view_min.x + 8.0f, view_max.y - size.y - 6.0f);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(ImVec2(pos.x - 4, pos.y - 2), ImVec2(pos.x + size.x + 4, pos.y + size.y + 2),
                      IM_COL32(0, 0, 0, 120));
    dl->AddText(pos, ImGui::GetColorU32(ImGuiCol_TextDisabled), text);
}

} // namespace

ViewportPanelResult draw_viewport_panel(ViewportRenderer& renderer, Camera& camera, RenderSettings& settings,
                                        const ViewportPanelState& state)
{
    ViewportPanelResult result;
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    ImGui::Begin(panel_names::viewport);
    ImGui::PopStyleVar();

    const ImVec2 size = ImGui::GetContentRegionAvail();
    if (size.x > 1.0f && size.y > 1.0f)
    {
        // Render at full pixel resolution on HiDPI displays.
        const ImVec2 fb_scale = ImGui::GetIO().DisplayFramebufferScale;
        renderer.resize(static_cast<uint32_t>(size.x * fb_scale.x), static_cast<uint32_t>(size.y * fb_scale.y));

        const ImVec2 view_min = ImGui::GetCursorScreenPos();
        const ImVec2 view_max(view_min.x + size.x, view_min.y + size.y);
        if (renderer.ready())
            ImGui::GetWindowDrawList()->AddImage(renderer.texture_id(), view_min, view_max);

        // Input surface for the camera. Overlay widgets submitted afterwards win the hover.
        ImGui::SetNextItemAllowOverlap();
        // Returns true on release over the surface (for any of the buttons).
        const bool released = ImGui::InvisibleButton(
            "##viewport_input", size,
            ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight | ImGuiButtonFlags_MouseButtonMiddle);
        const bool hovered = ImGui::IsItemHovered();
        const bool active = ImGui::IsItemActive();
        const ImGuiIO& io = ImGui::GetIO();
        if (hovered && io.MouseWheel != 0.0f)
            camera.zoom(io.MouseWheel);
        if (active && ImGui::IsMouseDragging(ImGuiMouseButton_Right))
            camera.orbit(io.MouseDelta.x, io.MouseDelta.y);
        if (active && ImGui::IsMouseDragging(ImGuiMouseButton_Middle))
            camera.pan(io.MouseDelta.x, io.MouseDelta.y, size.y);
        const bool keys = (hovered || ImGui::IsWindowFocused()) && !io.WantTextInput && !io.KeyCtrl;
        if (keys && ImGui::IsKeyPressed(ImGuiKey_F, false))
            camera.fit();
        if (keys && ImGui::IsKeyPressed(ImGuiKey_N, false))
            settings.labels.nodes = !settings.labels.nodes;
        if (keys && ImGui::IsKeyPressed(ImGuiKey_E, false))
            settings.labels.edges = !settings.labels.edges;
        if (keys && ImGui::IsKeyPressed(ImGuiKey_G, false))
            settings.labels.faces = !settings.labels.faces;
        // P pins an id lens at the mouse, Shift+P removes all pins.
        if (keys && ImGui::IsKeyPressed(ImGuiKey_P, false))
            (io.KeyShift ? result.clear_pins : result.pin) = true;

        if (state.labels)
            draw_id_labels(*state.labels, settings.labels, view_min, view_max);
        if (state.scene)
            draw_color_legends(*state.scene, view_min, view_max);
        draw_toolbar(camera, settings, state.active, view_min);
        const bool over_triad = draw_axis_triad(camera, view_min, view_max);
        result.view_size = {size.x, size.y};
        result.view_origin = {view_min.x, view_min.y};
        // The lens follows the mouse over the view, also while orbiting (item active).
        if ((hovered || active) && !over_triad)
            result.hover = Eigen::Vector2f(io.MousePos.x - view_min.x, io.MousePos.y - view_min.y);
        draw_status(view_min, view_max, state);
        draw_jobs(view_min, view_max, state);

        // Left click (press + release without dragging) selects.
        constexpr float click_tolerance_px = 3.0f;
        if (released && ImGui::IsMouseReleased(ImGuiMouseButton_Left) && !over_triad &&
            io.MouseDragMaxDistanceSqr[ImGuiMouseButton_Left] <= click_tolerance_px * click_tolerance_px &&
            renderer.ready())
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

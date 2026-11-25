#include "settings_panel.hpp"

#include "panel_names.hpp"
#include "render/camera.hpp"
#include "render/render_settings.hpp"
#include "render/viewport_renderer.hpp"
#include "vulkan/context.hpp"
#include "widgets.hpp"

#include <imgui.h>

#include <algorithm>

namespace mesh_tools::viewer
{

void draw_camera_preset_buttons(Camera& camera, bool compact)
{
    struct Preset
    {
        const char* label;
        const char* tooltip;
        ViewPreset preset;
    };
    static constexpr Preset presets[] = {
        {"+X", "Look along +X", ViewPreset::PosX},
        {"-X", "Look along -X", ViewPreset::NegX},
        {"+Y", "Look along +Y", ViewPreset::PosY},
        {"-Y", "Look along -Y", ViewPreset::NegY},
        {"+Z", "Look along +Z", ViewPreset::PosZ},
        {"-Z", "Look along -Z", ViewPreset::NegZ},
        {"Iso", "Isometric (space diagonal)", ViewPreset::Isometric},
    };

    if (ImGui::SmallButton("Fit"))
        camera.fit();
    widgets::item_tooltip("Fit the scene into the view (F)");

    // Lay buttons out in rows that fit the available width.
    const float spacing = ImGui::GetStyle().ItemSpacing.x;
    float x = ImGui::GetItemRectMax().x;
    const float right = ImGui::GetWindowPos().x + ImGui::GetWindowContentRegionMax().x;
    for (const auto& p : presets)
    {
        const float w = ImGui::CalcTextSize(p.label).x + ImGui::GetStyle().FramePadding.x * 2.0f;
        if (compact || x + spacing + w <= right)
            ImGui::SameLine();
        if (ImGui::SmallButton(p.label))
            camera.set_view(p.preset);
        widgets::item_tooltip(p.tooltip);
        x = ImGui::GetItemRectMax().x;
    }
}

void draw_settings_panel(RenderSettings& s, Camera& camera, const ViewportRenderer& renderer, const VulkanContext& ctx)
{
    ImGui::Begin(panel_names::settings);
    ImGui::PushItemWidth(-ImGui::GetFontSize() * 7.0f); // leave room for labels

    ImGui::SeparatorText("Display");
    ImGui::Checkbox("Surface", &s.show_surface);
    ImGui::Checkbox("Edges", &s.show_edges);
    ImGui::Checkbox("Nodes", &s.show_nodes);
    ImGui::Checkbox("Lighting", &s.lighting);

    ImGui::SeparatorText("Explode");
    ImGui::Checkbox("Exploded view", &s.explode.enabled); // animated in ExplodeControl::update()
    widgets::item_tooltip("Shrink every cell towards its center to look inside the mesh (Ctrl+Space)");
    if (ImGui::SliderFloat("Gap", &s.explode.gap, 0.05f, 0.9f, "%.2f") && s.explode.enabled)
        s.explode.value = s.explode.gap; // follow the slider directly while dragging

    ImGui::SeparatorText("Id Labels");
    IdLabelSettings& l = s.labels;
    ImGui::Checkbox("Nodes##ids", &l.nodes);
    widgets::item_tooltip("Node ids inside the node circles (N)");
    ImGui::SameLine();
    ImGui::Checkbox("Edges##ids", &l.edges);
    widgets::item_tooltip("Edge ids at the edge midpoints, between triangles pointing along the edge (E).\n"
                          "Solid frame: edge of the file (1D element), dim frame: induced by a face / element.");
    ImGui::SameLine();
    ImGui::Checkbox("Faces##ids", &l.faces);
    widgets::item_tooltip("Face ids at the face centers (G).\n"
                          "Framed: face of the file (2D element); unframed: induced by volume elements.");
    int scope = static_cast<int>(l.scope);
    if (ImGui::Combo("Show", &scope, "Around the mouse\0Everywhere readable\0"))
        l.scope = static_cast<IdLabelSettings::Scope>(scope);
    widgets::item_tooltip("Around the mouse: labels only inside the lens (and pinned lenses: P pins one at\n"
                          "the mouse, Shift+P removes them). Everywhere: every label that is readable.");
    ImGui::BeginDisabled(l.scope != IdLabelSettings::Scope::Lens);
    ImGui::SliderFloat("Lens radius", &l.radius, 40.0f, 800.0f, "%.0f px");
    ImGui::EndDisabled();
    ImGui::SliderFloat("Font size", &l.font_size, 6.0f, 40.0f, "%.0f px");
    widgets::item_tooltip("Normal label size; smaller where the elements are too small for it");
    ImGui::SliderFloat("Min font size", &l.min_font_size, 4.0f, 24.0f, "%.0f px");
    widgets::item_tooltip("Labels that would be smaller (not readable) are not shown");
    ImGui::SliderFloat("Magnification", &l.magnification, 1.0f, 4.0f, "%.1fx");
    widgets::item_tooltip("Labels near the mouse and pinned lenses grow by up to this factor,\n"
                          "so there also smaller elements get readable labels");
    ImGui::BeginDisabled(l.scope != IdLabelSettings::Scope::Lens);
    ImGui::SliderFloat("Size at border", &l.border_scale, 0.2f, 1.0f, "%.2fx");
    ImGui::EndDisabled();
    widgets::item_tooltip("Labels shrink towards the lens border down to this factor (also the readability\n"
                          "limit there), so they get smaller before the cutoff instead of vanishing");
    ImGui::Checkbox("Edge ids along the edge", &l.edge_aligned);
    widgets::item_tooltip("On: box and text rotated along the edge. Off: aligned with the screen,\n"
                          "the triangles point along the edge.");
    ImGui::SliderInt("Max labels", &l.max_labels, 10, 5000);
    ImGui::Checkbox("Hide occluded", &l.occlusion);
    widgets::item_tooltip("Only label what is visible. Off for transparent surfaces.");
    ImGui::SameLine();
    ImGui::Checkbox("Face id background", &l.face_background);

    ImGui::SeparatorText("Style");
    const float max_width = renderer.max_line_width();
    ImGui::BeginDisabled(max_width <= 1.0f);
    ImGui::SliderFloat("Edge width", &s.edge_width, 1.0f, std::min(max_width, 8.0f), "%.1f px");
    ImGui::SliderFloat("Hide edges below", &s.edge_min_length, 0.0f, 8.0f, "%.1f px");
    widgets::item_tooltip("Edges shorter than this on screen fade out (gone at half of it), so dense meshes\n"
                          "stay readable when zoomed out. 0 draws every edge. Off while the surface is hidden.");
    ImGui::EndDisabled();
    if (max_width <= 1.0f)
        widgets::help_marker("This GPU / driver does not support wide lines (wideLines feature).");
    ImGui::BeginDisabled(!ctx.enabled_features().largePoints);
    ImGui::SliderFloat("Node size", &s.node_scale, 0.05f, 1.0f, "%.2f x edge");
    widgets::item_tooltip("Node diameter relative to the mean edge length: nodes scale with zooming\n"
                          "like the elements, up to the maximum size.");
    ImGui::SliderFloat("Max node size", &s.node_max_size, 1.0f, 16.0f, "%.0f px");
    ImGui::SliderFloat("Hide nodes below", &s.node_min_size, 0.0f, 8.0f, "%.1f px");
    widgets::item_tooltip("Nodes smaller than this fade out (0: always shown), so zoomed out\n"
                          "dense meshes are not covered by nodes.");
    ImGui::EndDisabled();
    ImGui::ColorEdit3("Surface color", s.surface_color.data(), ImGuiColorEditFlags_NoInputs);
    widgets::item_tooltip("Surface color of objects colored by \"Solid Color\"");
    ImGui::SliderFloat("Opacity", &s.surface_opacity, 0.05f, 1.0f, "%.2f");
    widgets::item_tooltip("Surface opacity: below 1 the surfaces become transparent, so inner\n"
                          "surfaces (cavities, holes) show through. Edges / nodes stay opaque.");
    ImGui::ColorEdit3("Background", s.background.data(), ImGuiColorEditFlags_NoInputs);
    ImGui::ColorEdit3("Edges", s.edge_color.data(), ImGuiColorEditFlags_NoInputs);
    widgets::item_tooltip("Edge color on top of the surface");
    ImGui::ColorEdit3("Wireframe", s.wireframe_color.data(), ImGuiColorEditFlags_NoInputs);
    widgets::item_tooltip("Edge color when the surface is hidden");
    ImGui::ColorEdit3("Nodes", s.node_color.data(), ImGuiColorEditFlags_NoInputs);

    ImGui::SeparatorText("Selection");
    int method = static_cast<int>(s.pick_method);
    ImGui::Combo("Picking", &method, "Ray tracing (CPU)\0ID buffer (GPU)\0");
    s.pick_method = static_cast<PickMethod>(method);
    widgets::item_tooltip("Ray tracing: a ray through the clicked pixel is intersected with the triangles (BVH).\n"
                          "ID buffer: object / face ids are rendered and the clicked pixel is read back.\n"
                          "Both give the same result; the Log shows how long each pick took.");
    ImGui::Checkbox("Compare both methods", &s.pick_compare);
    widgets::item_tooltip("Runs the other method too and logs whether both agree.");
    ImGui::ColorEdit3("Highlight", s.highlight.color.data(), ImGuiColorEditFlags_NoInputs);
    ImGui::SliderFloat("Fill", &s.highlight.fill_alpha, 0.0f, 1.0f, "%.2f");
    ImGui::SliderFloat("Outline", &s.highlight.outline_width, 1.0f, 8.0f, "%.0f px");
    widgets::wrapped_text("Click: object, click again: cell. B+click: cell block. Shift+click: add / remove. "
                          "Ctrl+click: one level up. Esc: clear.");

    ImGui::SeparatorText("Camera");
    draw_camera_preset_buttons(camera, false);
    widgets::wrapped_text("RMB: rotate   MMB: pan   Wheel: zoom   F: fit");

    ImGui::PopItemWidth();
    ImGui::End();
}

} // namespace mesh_tools::viewer

#include "settings_panel.hpp"

#include "app_settings.hpp"
#include "panel_names.hpp"
#include "render/render_settings.hpp"
#include "render/viewport_renderer.hpp"
#include "vulkan/context.hpp"
#include "widgets.hpp"

#include <imgui.h>

#include <algorithm>

namespace mesh_tools::viewer
{

void draw_settings_panel(RenderSettings& s, const ViewportRenderer& renderer, const VulkanContext& ctx,
                         AppSettings* app)
{
    ImGui::Begin(panel_names::settings);
    // room right of the widgets for the longest label
    ImGui::PushItemWidth(widgets::item_width_for_labels({"Hide nodes below", "Hide edges below"}));

    ImGui::SeparatorText("Display");
    widgets::checkbox("Surface", &s.show_surface);
    widgets::item_tooltip("Toggle surface rendering (Shift+G)");
    widgets::checkbox("Edges", &s.show_edges);
    widgets::item_tooltip("Toggle mesh edges (Shift+E)");
    widgets::checkbox("Nodes", &s.show_nodes);
    widgets::item_tooltip("Toggle mesh nodes (Shift+N)");
    widgets::checkbox("Lighting", &s.lighting);
    widgets::same_line_if_fits(widgets::checkbox_width("Tint back faces"));
    widgets::checkbox("Tint back faces", &s.tint_back_faces);
    {
        const char* placements[] = {"Beside the view", "Over the view", "Hidden"};
        int placement = static_cast<int>(s.legend);
        if (ImGui::Combo("Color legends", &placement, placements, IM_ARRAYSIZE(placements)))
        {
            s.legend = static_cast<LegendPlacement>(placement);
        }
        widgets::item_tooltip("Beside the view: a strip that never covers the mesh");
    }
    widgets::item_tooltip("Magenta for surface faces seen from behind: on a closed surface with outward normals "
                          "none is visible from outside, so tinted faces are flipped cells");

    ImGui::SeparatorText("Explode");
    widgets::checkbox("Exploded view", &s.explode.enabled); // animated in ExplodeControl::update()
    widgets::item_tooltip("Shrink every cell towards its center to look inside the mesh (Shift+Space)");
    if (ImGui::SliderFloat("Gap", &s.explode.gap, 0.05f, 0.9f, "%.2f") && s.explode.enabled)
    {
        s.explode.value = s.explode.gap; // follow the slider directly while dragging
    }

    ImGui::SeparatorText("Id Labels");
    IdLabelSettings& l = s.labels;
    widgets::checkbox("Nodes##ids", &l.nodes);
    widgets::item_tooltip("Node ids inside node circles (N)");
    widgets::same_line_if_fits(widgets::checkbox_width("Edges##ids"));
    widgets::checkbox("Edges##ids", &l.edges);
    widgets::item_tooltip("Edge ids at edge midpoints (E)");
    widgets::same_line_if_fits(widgets::checkbox_width("Faces##ids"));
    widgets::checkbox("Faces##ids", &l.faces);
    widgets::item_tooltip("Face ids at face centers (G)");
    widgets::same_line_if_fits(widgets::checkbox_width("Cells##ids"));
    widgets::checkbox("Cells##ids", &l.elements);
    widgets::item_tooltip("Element / cell ids at cell centroids (C)");

    int scope = static_cast<int>(l.scope);
    if (ImGui::Combo("Show", &scope, "Selection + Hover\0Selection only\0Everywhere (zoomed in)\0"))
    {
        l.scope = static_cast<IdLabelSettings::Scope>(scope);
    }
    widgets::item_tooltip("Selection + Hover: labels selected cells (whole 3D element) plus the single hovered\n"
                          "face or element under the cursor.\n"
                          "Selection only: labels selected cells only (0 ms on mouse move).\n"
                          "Everywhere: camera-only zoomed-in labels across the view (0 ms on mouse move).");
    if (l.scope == IdLabelSettings::Scope::SelectionAndHover)
    {
        int target = static_cast<int>(l.hover_target);
        if (ImGui::Combo("Hover shows", &target, "Surface face only\0Whole element (3D)\0"))
        {
            l.hover_target = static_cast<IdLabelSettings::Target>(target);
        }
        widgets::item_tooltip("Surface face only: labels just the hit boundary face (e.g. 1 triangle).\n"
                              "Whole element: labels the entire owning element (e.g. all 4 faces, 6 edges, 4 nodes\n"
                              "of a tetrahedron), dimming interior faces to show depth.");
    }
    ImGui::SliderFloat("Font size", &l.font_size, 8.0f, 32.0f, "%.0f px");
    widgets::item_tooltip("Fixed label font size");
    widgets::checkbox("Edge ids along edge", &l.edge_aligned);
    widgets::item_tooltip("On: box and text rotated along the edge with pointer tips.\n"
                          "Off: clean upright pill at the edge midpoint.");
    if (l.scope == IdLabelSettings::Scope::Everywhere)
    {
        ImGui::SliderInt("Max labels", &l.max_labels, 20, 2000);
        widgets::checkbox("Hide occluded", &l.occlusion);
        widgets::item_tooltip("Hide labels behind the mesh (off for transparent surfaces).");
    }

    if (app)
    {
        ImGui::SeparatorText("Application");
        widgets::checkbox("Render on demand", &app->render_on_demand);
        widgets::item_tooltip("Draw only when something changes (input, animations, playback, loading):\n"
                              "the GPU idles otherwise (battery, heat). Off: draw every frame.");
        widgets::checkbox("VSync", &app->vsync);
        widgets::item_tooltip("Synchronize presentation with the display refresh rate (FIFO).\n"
                              "Off: uncapped frame rate (MAILBOX / IMMEDIATE when supported).");

        // the sample counts this device supports (all 3D views)
        static constexpr int counts[] = {1, 2, 4, 8};
        const char* names[] = {"Off", "2x MSAA", "4x MSAA", "8x MSAA"};
        int current = 0;
        for (int i = 0; i < 4; ++i)
        {
            if (counts[i] == app->msaa_samples)
            {
                current = i;
            }
        }
        if (ImGui::BeginCombo("Anti-aliasing", names[current]))
        {
            for (int i = 0; i < 4; ++i)
            {
                const bool supported =
                    ctx.max_usable_samples(static_cast<VkSampleCountFlagBits>(counts[i])) == counts[i];
                ImGui::BeginDisabled(!supported);
                if (ImGui::Selectable(names[i], i == current))
                {
                    app->msaa_samples = counts[i];
                }
                ImGui::EndDisabled();
            }
            ImGui::EndCombo();
        }
        widgets::item_tooltip("Smooth edges of the 3D views: more samples per pixel look better and cost more\n"
                              "GPU time and memory (lower it on slow or integrated GPUs). Off: fastest.\n"
                              "Counts this GPU does not support are disabled.");

        ImGui::SliderFloat("Progress after", &app->progress_delay_ms, 0.0f, 2000.0f, "%.0f ms",
                           ImGuiSliderFlags_Logarithmic);
        widgets::item_tooltip("Progress bars and \"working\" indicators appear only once a background job\n"
                              "(loading, filters, exploded geometry) has run this long: shorter jobs would only\n"
                              "flicker, e.g. steps loading while a time series plays. 0: always shown.");

        widgets::checkbox("Save layout on exit", &app->save_layout);
        widgets::item_tooltip("On: closing the viewer saves the window layout (panel sizes, docking) and\n"
                              "these application settings, and the next start restores them.\n"
                              "Off: the next start uses the default layout and settings.");
        widgets::same_line_if_fits(widgets::button_width("Reset layout", true));
        if (ImGui::SmallButton("Reset layout"))
        {
            app->reset_layout = true;
        }
        widgets::item_tooltip("Back to the default window layout (panels, sizes, docking).");
    }

    ImGui::SeparatorText("Style");
    const float max_width = renderer.max_line_width();
    ImGui::BeginDisabled(max_width <= 1.0f);
    ImGui::SliderFloat("Edge width", &s.edge_width, 1.0f, std::min(max_width, 8.0f), "%.1f px");
    ImGui::SliderFloat("Hide edges below", &s.edge_min_length, 0.0f, 8.0f, "%.1f px");
    widgets::item_tooltip("Edges shorter than this on screen fade out (gone at half of it), and dense edges\n"
                          "are drawn fainter, like thinner lines, so zoomed out meshes stay readable and\n"
                          "even. 0 draws every edge, opaque. Off while the surface is hidden.");
    ImGui::EndDisabled();
    if (max_width <= 1.0f)
    {
        widgets::help_marker("This GPU / driver does not support wide lines (wideLines feature).");
    }
    ImGui::BeginDisabled(!ctx.enabled_features().largePoints);
    ImGui::SliderFloat("Node size", &s.node_scale, 0.05f, 1.0f, "%.2f x edge");
    widgets::item_tooltip("Node diameter relative to the edge length of its element: nodes scale with zooming\n"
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
    widgets::checkbox("Compare both methods", &s.pick_compare);
    widgets::item_tooltip("Runs the other method too and logs whether both agree.");
    ImGui::ColorEdit3("Highlight", s.highlight.color.data(), ImGuiColorEditFlags_NoInputs);
    ImGui::SliderFloat("Fill", &s.highlight.fill_alpha, 0.0f, 1.0f, "%.2f");
    ImGui::SliderFloat("Outline", &s.highlight.outline_width, 1.0f, 8.0f, "%.0f px");
    widgets::wrapped_text("Right click: object, again: cell. B+click: cell block. Shift+click: add / remove. "
                          "Ctrl+click: one level up. Ctrl+A: all on this level. Delete: remove meshes. "
                          "Esc: clear.");

    ImGui::PopItemWidth();
    ImGui::End();
}

} // namespace mesh_tools::viewer

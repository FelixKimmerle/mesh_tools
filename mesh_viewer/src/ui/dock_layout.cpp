#include "dock_layout.hpp"

#include "panel_names.hpp"

#include <imgui.h>
#include <imgui_internal.h> // DockBuilder API

#include <algorithm>

namespace mesh_tools::viewer
{

namespace
{

// The id part of a window name ("label###id" -> "id"): what ImGui identifies the window by.
std::string window_id(const std::string& name)
{
    const size_t at = name.find("###");
    return at == std::string::npos ? name : name.substr(at + 3);
}

// Docks `view` next to the views in `node` (split to the right; the existing panels stay left).
// Returns the node the next view is split off.
ImGuiID add_view(ImGuiID node, const std::string& view)
{
    ImGuiID left = 0;
    const ImGuiID right = ImGui::DockBuilderSplitNode(node, ImGuiDir_Right, 0.5f, nullptr, &left);
    ImGui::DockBuilderDockWindow(view.c_str(), right);
    return right;
}

ImGuiID build_layout(ImGuiID dockspace_id, ImVec2 size, bool reduced, const std::vector<std::string>& views)
{
    ImGui::DockBuilderRemoveNode(dockspace_id);
    ImGui::DockBuilderAddNode(dockspace_id, ImGuiDockNodeFlags_DockSpace);
    ImGui::DockBuilderSetNodeSize(dockspace_id, size);

    ImGuiID main = dockspace_id;
    if (!reduced)
    {
        // Fixed sizes in font heights (they scale with the display), not shares of the window: the
        // panels hold text, and ImGui keeps their sizes when the window is resized (the 3D views
        // take the difference). In the initial 1280 x 800 window: 26.7 % of the width each, 20 %
        // of the height for the Log. In a small window at most a third each, so the views stay.
        const float em = ImGui::GetFontSize();
        const float side_px = std::min(17.0f * em, size.x / 3.0f);
        const float log_px = std::min(8.0f * em, size.y / 3.0f);
        const ImGuiID bottom = ImGui::DockBuilderSplitNode(main, ImGuiDir_Down, log_px / size.y, nullptr, &main);
        const ImGuiID left = ImGui::DockBuilderSplitNode(main, ImGuiDir_Left, side_px / size.x, nullptr, &main);
        const ImGuiID right =
            ImGui::DockBuilderSplitNode(main, ImGuiDir_Right, side_px / (size.x - side_px), nullptr, &main);
        ImGui::DockBuilderDockWindow(panel_names::imgui_demo, main);
        ImGui::DockBuilderDockWindow(panel_names::scene, left);
        // Settings and Properties share the right node as tabs, Settings first and in front; drag a
        // tab to stack them instead.
        ImGui::DockBuilderDockWindow(panel_names::settings, right);
        ImGui::DockBuilderDockWindow(panel_names::properties, right);
        ImGui::DockBuilderDockWindow(panel_names::log, bottom);
    }
    // the views side by side, equal widths
    ImGuiID node = main;
    for (size_t i = 0; i < views.size(); ++i)
    {
        if (i + 1 < views.size())
        {
            ImGuiID rest = 0;
            const float share = 1.0f / float(views.size() - i);
            const ImGuiID here = ImGui::DockBuilderSplitNode(node, ImGuiDir_Left, share, nullptr, &rest);
            ImGui::DockBuilderDockWindow(views[i].c_str(), here);
            node = rest;
        }
        else
        {
            ImGui::DockBuilderDockWindow(views[i].c_str(), node);
        }
    }
    ImGui::DockBuilderFinish(dockspace_id);
    return node;
}

} // namespace

void draw_dockspace(DockLayoutState& state, bool reduced, const std::vector<std::string>& views)
{
    const ImGuiViewport* viewport = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(viewport->WorkPos);
    ImGui::SetNextWindowSize(viewport->WorkSize);
    ImGui::SetNextWindowViewport(viewport->ID);

    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoTitleBar |
                                   ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                                   ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoNavFocus;

    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 1.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    ImGui::Begin("MainWorkspace", nullptr, flags);
    ImGui::PopStyleVar(3);

    const ImGuiID dockspace_id = ImGui::GetID("MainDockSpace");
    ImGui::DockSpace(dockspace_id, ImVec2(0.0f, 0.0f), ImGuiDockNodeFlags_None);

    if (!state.built || state.reduced != reduced)
    {
        state.built = true;
        state.reduced = reduced;
        state.viewport_focused = false;
        state.views_node = build_layout(dockspace_id, viewport->Size, reduced, views);
    }
    else
    {
        for (const std::string& view : views)
        {
            const bool known = std::any_of(state.views.begin(), state.views.end(),
                                           [&](const std::string& v) { return window_id(v) == window_id(view); });
            if (!known)
            {
                // a new view: beside the views if their node still exists (the user may have
                // rearranged everything), else it floats
                if (ImGui::DockBuilderGetNode(state.views_node))
                {
                    state.views_node = add_view(state.views_node, view);
                    ImGui::DockBuilderFinish(dockspace_id);
                }
            }
        }
    }
    state.views = views;
    ImGui::End();
}

void focus_viewport_once(DockLayoutState& state, const std::string& first_view)
{
    if (!state.viewport_focused)
    {
        state.viewport_focused = true;
        if (!state.reduced)
        {
            ImGui::SetWindowFocus(panel_names::settings); // front tab of the right dock node
        }
        ImGui::SetWindowFocus(first_view.c_str());
    }
}

} // namespace mesh_tools::viewer

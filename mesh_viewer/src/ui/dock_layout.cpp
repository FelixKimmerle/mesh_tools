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

// Finds the live dock node of the main (or any existing docked) 3D view, falling back to
// the cached node or dockspace central node so newly added views never spawn floating.
ImGuiID find_views_dock_node(const DockLayoutState& state, ImGuiID dockspace_id)
{
    for (const std::string& existing : state.views)
    {
        if (ImGuiWindow* win = ImGui::FindWindowByName(existing.c_str()))
        {
            if (win->DockId != 0 && ImGui::DockBuilderGetNode(win->DockId))
            {
                return win->DockId;
            }
        }
    }
    if (state.views_node != 0 && ImGui::DockBuilderGetNode(state.views_node))
    {
        return state.views_node;
    }
    if (ImGuiDockNode* central = ImGui::DockBuilderGetCentralNode(dockspace_id))
    {
        return central->ID;
    }
    return dockspace_id;
}

ImGuiID build_layout(ImGuiID dockspace_id, ImVec2 size, bool reduced, LayoutPreset preset,
                     const std::vector<std::string>& views)
{
    ImGui::DockBuilderRemoveNode(dockspace_id);
    ImGui::DockBuilderAddNode(dockspace_id, ImGuiDockNodeFlags_DockSpace);
    ImGui::DockBuilderSetNodeSize(dockspace_id, size);

    ImGuiID main = dockspace_id;
    if (!reduced)
    {
        // Fixed sizes in font heights (they scale with the display), not shares of the window: the
        // panels hold text, and ImGui keeps their sizes when the window is resized (the 3D views
        // take the difference).
        const float em = ImGui::GetFontSize();
        const float side_px = std::min(17.0f * em, size.x / 3.0f);
        const float log_px = std::min(8.0f * em, size.y / 3.0f);
        if (preset == LayoutPreset::Compact)
        {
            // Single left sidebar (Scene on top, Settings + Properties tabs below);
            // the 3D views and Log share the full remaining width on the right.
            const ImGuiID sidebar = ImGui::DockBuilderSplitNode(main, ImGuiDir_Left, side_px / size.x, nullptr, &main);
            ImGuiID inspector_node = 0;
            const ImGuiID scene_node =
                ImGui::DockBuilderSplitNode(sidebar, ImGuiDir_Up, 0.35f, nullptr, &inspector_node);
            const ImGuiID bottom = ImGui::DockBuilderSplitNode(main, ImGuiDir_Down, log_px / size.y, nullptr, &main);
            ImGui::DockBuilderDockWindow(panel_names::scene, scene_node);
            ImGui::DockBuilderDockWindow(panel_names::settings, inspector_node);
            ImGui::DockBuilderDockWindow(panel_names::properties, inspector_node);
            ImGui::DockBuilderDockWindow(panel_names::parallax, inspector_node);
            ImGui::DockBuilderDockWindow(panel_names::headset, inspector_node);
            ImGui::DockBuilderDockWindow(panel_names::stereo, inspector_node);
            ImGui::DockBuilderDockWindow(panel_names::log, bottom);
        }
        else
        {
            const ImGuiID bottom = ImGui::DockBuilderSplitNode(main, ImGuiDir_Down, log_px / size.y, nullptr, &main);
            const ImGuiID left = ImGui::DockBuilderSplitNode(main, ImGuiDir_Left, side_px / size.x, nullptr, &main);
            const ImGuiID right =
                ImGui::DockBuilderSplitNode(main, ImGuiDir_Right, side_px / (size.x - side_px), nullptr, &main);
            ImGui::DockBuilderDockWindow(panel_names::scene, left);
            // Settings and Properties share the right node as tabs, Settings first and in front; drag a
            // tab to stack them instead.
            ImGui::DockBuilderDockWindow(panel_names::settings, right);
            ImGui::DockBuilderDockWindow(panel_names::properties, right);
            ImGui::DockBuilderDockWindow(panel_names::parallax, right);
            ImGui::DockBuilderDockWindow(panel_names::headset, right);
            ImGui::DockBuilderDockWindow(panel_names::stereo, right);
            ImGui::DockBuilderDockWindow(panel_names::log, bottom);
        }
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
        state.views_node = build_layout(dockspace_id, viewport->Size, reduced, state.preset, views);
    }
    else if (!state.views.empty())
    {
        bool docked_any = false;
        for (const std::string& view : views)
        {
            const bool known = std::any_of(state.views.begin(), state.views.end(),
                                           [&](const std::string& v) { return window_id(v) == window_id(view); });
            if (!known)
            {
                // Dock newly opened views tabbed into the main view's dock node and focus them.
                const ImGuiID target = find_views_dock_node(state, dockspace_id);
                ImGui::DockBuilderDockWindow(view.c_str(), target);
                state.views_node = target;
                state.pending_focus = view;
                docked_any = true;
            }
        }
        if (docked_any)
        {
            ImGui::DockBuilderFinish(dockspace_id);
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
            ImGui::SetWindowFocus(panel_names::settings); // front tab of the inspector dock node
        }
        ImGui::SetWindowFocus(first_view.c_str());
    }
    if (!state.pending_focus.empty())
    {
        ImGui::SetWindowFocus(state.pending_focus.c_str());
        state.pending_focus.clear();
    }
}

} // namespace mesh_tools::viewer

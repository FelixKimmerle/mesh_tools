#include "dock_layout.hpp"

#include "panel_names.hpp"

#include <imgui.h>
#include <imgui_internal.h> // DockBuilder API

namespace mesh_tools::viewer
{

namespace
{

void build_layout(ImGuiID dockspace_id, ImVec2 size, bool reduced)
{
    ImGui::DockBuilderRemoveNode(dockspace_id);
    ImGui::DockBuilderAddNode(dockspace_id, ImGuiDockNodeFlags_DockSpace);
    ImGui::DockBuilderSetNodeSize(dockspace_id, size);
    if (reduced)
    {
        ImGui::DockBuilderDockWindow(panel_names::viewport, dockspace_id);
        ImGui::DockBuilderFinish(dockspace_id);
        return;
    }

    ImGuiID main = dockspace_id;
    const ImGuiID bottom = ImGui::DockBuilderSplitNode(main, ImGuiDir_Down, 0.20f, nullptr, &main);
    const ImGuiID left = ImGui::DockBuilderSplitNode(main, ImGuiDir_Left, 0.20f, nullptr, &main);
    const ImGuiID right = ImGui::DockBuilderSplitNode(main, ImGuiDir_Right, 0.25f, nullptr, &main);

    ImGui::DockBuilderDockWindow(panel_names::imgui_demo, main);
    ImGui::DockBuilderDockWindow(panel_names::viewport, main);
    ImGui::DockBuilderDockWindow(panel_names::scene, left);
    // Properties and Settings share the right node as tabs; drag a tab to stack them instead.
    ImGui::DockBuilderDockWindow(panel_names::properties, right);
    ImGui::DockBuilderDockWindow(panel_names::settings, right);
    ImGui::DockBuilderDockWindow(panel_names::log, bottom);
    ImGui::DockBuilderFinish(dockspace_id);
}

} // namespace

void draw_dockspace(DockLayoutState& state, bool reduced)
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
        build_layout(dockspace_id, viewport->Size, reduced);
    }
    ImGui::End();
}

void focus_viewport_once(DockLayoutState& state)
{
    if (!state.viewport_focused)
    {
        state.viewport_focused = true;
        if (!state.reduced)
        {
            ImGui::SetWindowFocus(panel_names::properties); // front tab of the right dock node
        }
        ImGui::SetWindowFocus(panel_names::viewport);
    }
}

} // namespace mesh_tools::viewer

#pragma once

#include <imgui.h>

#include <string>
#include <vector>

namespace mesh_tools::viewer
{

// Which layout the dock space was built for (one per Application: each has its own ImGui context).
struct DockLayoutState
{
    bool built = false;
    bool reduced = false;
    bool viewport_focused = false;
    std::vector<std::string> views; // the 3D view panels it knows
    ImGuiID views_node = 0;         // where the next new view is split off
};

// Full-window dock space below the main menu bar. The layout is (re)built on the first call and
// whenever `reduced` changes: the full layout has Scene (left), Properties + Settings as tabs
// (right), Log (bottom) and the 3D views (center, side by side); the reduced one only the 3D
// views. A view panel added later is split off to the right of the views.
void draw_dockspace(DockLayoutState& state, bool reduced, const std::vector<std::string>& views);

// Brings the first 3D view to front once (after the layout was built).
// Call after all panels have been submitted (so the windows exist).
void focus_viewport_once(DockLayoutState& state, const std::string& first_view);

} // namespace mesh_tools::viewer

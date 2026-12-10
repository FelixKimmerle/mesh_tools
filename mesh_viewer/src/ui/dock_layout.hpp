#pragma once

namespace mesh_tools::viewer
{

// Which layout the dock space was built for (one per Application: each has its own ImGui context).
struct DockLayoutState
{
    bool built = false;
    bool reduced = false;
    bool viewport_focused = false;
};

// Full-window dock space below the main menu bar. The layout is (re)built on the first call and
// whenever `reduced` changes: the full layout has Scene (left), Properties + Settings as tabs
// (right), Log (bottom) and the 3D Viewport (center); the reduced one only the 3D Viewport.
void draw_dockspace(DockLayoutState& state, bool reduced);

// Brings the 3D viewport tab to front once (after the layout was built).
// Call after all panels have been submitted (so the window exists).
void focus_viewport_once(DockLayoutState& state);

} // namespace mesh_tools::viewer

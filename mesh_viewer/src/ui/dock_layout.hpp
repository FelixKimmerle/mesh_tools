#pragma once

namespace mesh_tools::viewer
{

// Full-window dock space below the main menu bar. On the first call the
// default layout is built: Scene (left), Properties + Settings as tabs (right),
// Log (bottom), 3D Viewport (center).
void draw_dockspace();

// Brings the 3D viewport tab to front on the first frame.
// Call after all panels have been submitted (so the window exists).
void focus_viewport_once();

} // namespace mesh_tools::viewer

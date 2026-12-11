#pragma once

#include "widgets.hpp"

#include "scene/scene.hpp"

namespace mesh_tools::viewer
{

// Details of the selected mesh (or cell block): sizes, bounds, blocks, data arrays.
// Mesh configuration and operations (transform, convert to simplices, ...) go here later.
// Returns the camera shortcut pressed in the panel (F / Ctrl+F / Shift+F: about the selection).
widgets::CameraKey draw_properties_panel(Scene& scene, Selection& selection);

} // namespace mesh_tools::viewer

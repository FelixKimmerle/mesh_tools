#pragma once

#include "widgets.hpp"

#include "scene/scene.hpp"

namespace mesh_tools::viewer
{

// Details of the selected mesh (or cell block): sizes, bounds, blocks, data arrays.
// Coloring acts on `view` (the active 3D view); `view_label` (if non-null) is shown in the header.
// Returns the selection shortcut pressed in the panel (widgets::PanelKey).
widgets::PanelKey draw_properties_panel(Scene& scene, Selection& selection, View* view = nullptr,
                                        const char* view_label = nullptr);

} // namespace mesh_tools::viewer

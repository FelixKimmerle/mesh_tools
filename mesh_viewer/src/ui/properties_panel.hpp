#pragma once

#include "scene/scene.hpp"

namespace mesh_tools::viewer
{

// Details of the selected mesh (or cell block): sizes, bounds, blocks, data arrays.
// Mesh configuration and operations (transform, convert to simplices, ...) go here later.
void draw_properties_panel(Scene& scene, const Selection& selection);

} // namespace mesh_tools::viewer

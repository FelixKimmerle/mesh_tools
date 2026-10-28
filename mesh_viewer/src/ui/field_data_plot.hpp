#pragma once

#include "scene/scene.hpp"

namespace mesh_tools::viewer
{

// Plot of the field data of a mesh (Properties panel, "Field data").
//
// Field data is not tied to points or cells (any tuple count), so it is
// plotted instead of colored: x = tuple index, one line per component (or
// transposed). Arrays with the same shape can be overlaid, e.g. initial /
// final / ground truth.
void draw_field_data_plot(const SceneObject& obj);

} // namespace mesh_tools::viewer

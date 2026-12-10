#pragma once

#include <imgui.h>

namespace mesh_tools::viewer
{

struct SceneObject;
class Scene;
struct ColorMap;

// "Solid Color" / point data / cell data combo plus the component combo
// (Magnitude, X, Y, Z, ...; Real / Imag / ... for complex data), like
// ParaView's coloring toolbar. Returns true if the coloring changed.
bool draw_color_by_combos(SceneObject& obj, float field_width, float component_width);

// Full coloring section (Properties panel): combos, color map, range, legend.
void draw_coloring_section(SceneObject& obj);

// Horizontal or vertical gradient of a color map (t = 0 at the left / bottom).
void draw_color_map_gradient(ImDrawList* dl, ImVec2 min, ImVec2 max, const ColorMap& map, bool vertical);

} // namespace mesh_tools::viewer

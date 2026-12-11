#pragma once

#include <imgui.h>

namespace mesh_tools::viewer
{

struct SceneObject;
struct View;
class Scene;
struct ColorMap;

// "Solid Color" / point data / cell data combo plus the component combo
// (Magnitude, X, Y, Z, ...; Real / Imag / ... for complex data), like
// ParaView's coloring toolbar. Edits `view`'s coloring for `obj` (or `obj.color` when `view` is null).
// Returns true if the coloring changed.
bool draw_color_by_combos(SceneObject& obj, View* view, float field_width, float component_width);

// Full coloring section (Properties panel): combos, color map, range, legend.
// Acts on `view`'s coloring for `obj` (or `obj.color` when `view` is null).
void draw_coloring_section(SceneObject& obj, View* view);

// Horizontal or vertical gradient of a color map (t = 0 at the left / bottom).
void draw_color_map_gradient(ImDrawList* dl, ImVec2 min, ImVec2 max, const ColorMap& map, bool vertical);

// Color map dropdown (with inline gradient previews) plus a preview strip below it.
// Returns true if `color_map` changed.
bool draw_color_map_picker(const char* label, size_t& color_map, float bar_width = 0.0f);

} // namespace mesh_tools::viewer

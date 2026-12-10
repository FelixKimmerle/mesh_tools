#pragma once

#include <imgui.h>

#include <string>
#include <vector>

namespace mesh_tools::viewer
{

class Scene;
struct View;

// Tick marks of a color legend, like a matplotlib colorbar: "nice" values (steps of 1, 2, 5
// times a power of ten) inside [lo, hi], labelled short, with a shared power of ten in
// `exponent` ("×10⁻⁴", empty if none) when the values are very small or large.
struct LegendTicks
{
    std::vector<double> values; // ascending, within [lo, hi]
    std::vector<std::string> labels;
    std::string exponent;
};
LegendTicks legend_ticks(double lo, double hi, int max_ticks = 6);

// Width of the strip beside a view of `view_height` that the legends of the colored objects
// shown in `view` need (LegendPlacement::Side); 0 if there is none.
float color_legends_width(const Scene& scene, const View& view, float view_height);

// Color legends of the visible colored objects in the area [min, max]: the strip beside the
// view (`overlay` false: legends fill it from the right), or the view itself (`overlay` true:
// stacked up from its bottom right corner, over the mesh).
// `light_background`: dark text (a strip on a light image background).
void draw_color_legends(const Scene& scene, const View& view, ImVec2 min, ImVec2 max, bool overlay,
                        bool light_background = false);

} // namespace mesh_tools::viewer

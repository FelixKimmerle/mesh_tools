#pragma once

#include "scene/scene.hpp"

namespace mesh_tools::viewer
{

// Properties panel pages of the pipeline items (called by draw_properties_panel()).

// Filter: name, status, inputs (re-connectable), outputs, parameters.
void draw_filter_properties(Scene& scene, Selection& selection, FilterNode& node);
// Glyph set: origin, statistics and display settings (size, thickness, coloring).
void draw_glyph_properties(Scene& scene, Selection& selection, GlyphObject& glyphs);

} // namespace mesh_tools::viewer

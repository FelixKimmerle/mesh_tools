#pragma once

#include "pipeline/filters.hpp"
#include "selection.hpp"

#include <string>

namespace mesh_tools::viewer
{

struct GlyphObject;
struct MeshInfo;
class Scene;

// The arrows on a mesh, for somebody who only wants to see them and does not know about filters (the menu in VR): the
// first Glyphs filter on it.
struct MeshArrows
{
    ObjectId filter = 0;           // 0: there are none
    GlyphParameters parameters;    // of the filter
    GlyphObject* glyphs = nullptr; // what is drawn, and how; null: not yet
    bool working = false;
    std::string problem; // why there are none in spite of the filter
};
MeshArrows arrows_on(Scene& scene, ObjectId mesh);
// Draws these arrows on the mesh, or none without a field.
void set_arrows(Scene& scene, ObjectId mesh, const GlyphParameters& parameters);

} // namespace mesh_tools::viewer

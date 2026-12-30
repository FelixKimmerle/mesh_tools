#include "mesh_arrows.hpp"

#include "scene.hpp"

#include <algorithm>

namespace mesh_tools::viewer
{

MeshArrows arrows_on(Scene& scene, ObjectId mesh)
{
    MeshArrows out;
    for (const auto& node : scene.filters())
    {
        const std::optional<GlyphParameters> parameters = glyph_parameters(*node->filter);
        if (parameters && !node->inputs.empty() && node->inputs[0] == mesh)
        {
            out.filter = node->id;
            out.parameters = *parameters;
            out.glyphs = node->outputs.empty() ? nullptr : scene.find_glyphs(node->outputs[0]);
            out.working = node->running();
            out.problem = node->error;
            break;
        }
    }
    return out;
}

void set_arrows(Scene& scene, ObjectId mesh, const GlyphParameters& parameters)
{
    ObjectId filter = arrows_on(scene, mesh).filter;
    if (parameters.field.empty())
    {
        if (filter)
        {
            scene.remove(filter);
        }
        return;
    }
    if (!filter)
    {
        filter = scene.add_filter("Glyphs", mesh);
    }
    if (FilterNode* node = scene.find_filter(filter))
    {
        set_glyph_parameters(*node->filter, parameters);
        scene.touch(filter);
    }
}

} // namespace mesh_tools::viewer

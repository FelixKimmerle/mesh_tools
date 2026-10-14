#pragma once

#include "scene/scene.hpp"

#include <array>

#include <optional>

namespace mesh_tools::viewer
{

struct ScenePanelActions
{
    std::optional<ObjectId> remove;
    std::optional<ObjectId> focus; // frame this object in the viewport
};

// Entity browser: one tree node per mesh, its cell blocks as children.
// Click selects (shown in the Properties panel), the eye column toggles visibility.
// A selected cell highlights its cell block row (no rows per cell).
// `reveal`: the selection changed elsewhere (viewport click) - open its tree
// node and scroll it into view. Selected rows are tinted with `highlight_color`
// (the color of the selection in the 3D view).
ScenePanelActions draw_scene_panel(Scene& scene, Selection& selection, const std::array<float, 4>& highlight_color,
                                   bool reveal = false);

} // namespace mesh_tools::viewer

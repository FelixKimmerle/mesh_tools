#pragma once

#include "widgets.hpp"

#include "scene/scene.hpp"

#include <array>
#include <optional>
#include <vector>
#include <string>

namespace mesh_tools::viewer
{

struct View;

struct ScenePanelActions
{
    std::optional<ObjectId> remove; // with everything depending on it
    std::optional<ObjectId> focus;  // frame this object in the viewport
    bool focus_selection = false;   // frame the selection (double-click on a block)
    widgets::PanelKey key = widgets::PanelKey::None; // F, Ctrl+F, Shift+F, Ctrl+A, Delete in the panel
    struct AddFilter
    {
        std::string type;
        ObjectId input = 0;
    };
    std::optional<AddFilter> add_filter;
};

// Entity browser: the pipeline as a tree. Each data object (mesh, glyph set)
// shows its cell blocks and the filters fed by it; each filter shows its
// outputs, which again show their filters:
//
//   heart.vtu                      (mesh, loaded)
//     Tetrahedron_block            (cell block)
//     [f] Gradient 1  <- heart.vtu (filter, with its input)
//       Gradient 1/mesh            (output data)
//         [f] Glyphs 1 <- Gradient 1/mesh
//           Glyphs 1/glyphs
//
// Right click on a data object: add a filter. Every row is selectable and
// shows its settings in the Properties panel.
// Click selects (shown in the Properties panel), the eye column toggles visibility.
// A selected cell highlights its cell block row (no rows per cell).
// `reveal`: the selection changed elsewhere (viewport click) - open its tree
// node and scroll it into view. Selected rows are tinted with `highlight_color`
// (the color of the selection in the 3D view). One eye column per view (`views`): an item's
// visibility in that view; `active`: the view the context menu's Show / Hide acts on.
ScenePanelActions draw_scene_panel(Scene& scene, Selection& selection, const std::array<float, 4>& highlight_color,
                                   bool reveal, const std::vector<View*>& views, size_t active);

} // namespace mesh_tools::viewer

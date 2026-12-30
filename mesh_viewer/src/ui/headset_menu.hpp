#pragma once

#include "headset_ui.hpp"
#include "scene/mesh_arrows.hpp"
#include "scene/selection.hpp"

#include <cstddef>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

class MeshFolder;
class Scene;
struct SceneObject;
struct Transport;
struct View;

enum class HeadsetMenuPage
{
    Scene,
    Data,
    Open,
    Moving,
    Picture,
    Controls,
};

// What the menu inside VR shows and changes.
struct HeadsetMenuState
{
    headset::HeadsetSettings& settings;
    const HeadsetStatus& status;
    View& view;
    const Scene& scene;             // what is open, and being opened
    MeshFolder& folder;             // to open others from
    SceneObject* colored = nullptr; // the mesh that the page about data is about, if it is clear which
    MeshArrows arrows;              // on that mesh
    Transport* time = nullptr;      // the time steps, if there are any
    bool can_undo = false;
    bool labels_waiting = false; // for the numbering of edges and faces
    bool& window_in_stereo;      // for the others in the room, with colored glasses
};

struct HeadsetMenuActions
{
    bool close = false;
    bool place = false; // the scene in front of the viewer
    bool go_inside = false;
    bool undo = false;
    bool return_parts = false;
    bool resolution = false;         // changed, and let go
    std::optional<double> true_size; // meters per unit
    std::optional<size_t> time_step;
    std::optional<std::filesystem::path> open; // this mesh, instead of what there is ...
    bool add = false;                          // ... or together with it
    std::optional<ObjectId> remove;            // a mesh
    std::optional<ObjectId> select;            // a mesh, instead of what is selected
    std::optional<GlyphParameters> arrows;     // on the colored mesh; without a field: none
};

// Fills the current ImGui display (a Canvas) with the menu. Made for pointing at from a distance: everything is
// a large button or slider, and nothing is hidden in a tooltip.
HeadsetMenuActions draw_headset_menu(HeadsetMenuState state, HeadsetMenuPage& page);

// What a controller does now, for a card beside it. `hand`: 0 left, 1 right.
struct ControlSituation
{
    bool held = false;          // the scene, by a hand
    bool by_this = false;       // by this one
    bool object = true;         // the scene is one, rather than a place around the viewer
    bool up_down = false;       // headset::HandState::up_down
    bool stick_presses = false; // headset::HandState::stick_presses
};
std::vector<ControlHint> control_hints(size_t hand, const headset::HeadsetSettings& settings,
                                       const ControlSituation& now);

} // namespace mesh_tools::viewer

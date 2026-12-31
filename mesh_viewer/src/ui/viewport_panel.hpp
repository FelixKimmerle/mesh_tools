#pragma once

#include "widgets.hpp"

#include "labels/id_labels.hpp"
#include "render/anaglyph.hpp"
#include "scene/job_progress.hpp"
#include "scene/selection.hpp"

#include <Eigen/Dense>
#include <imgui.h>

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace mesh_tools::viewer
{

class ViewportRenderer;
class Camera;
class Scene;
struct RenderSettings;
class StereoPicture;
struct SceneObject;
struct Timeline;
struct View;

struct ViewportPanelState
{
    bool busy = false;                       // background jobs running (shown as a hint)
    std::vector<JobProgress::Snapshot> jobs; // shown as progress bars
    const Scene* scene = nullptr;            // for the color legends
    SceneObject* active = nullptr;           // object the coloring toolbar acts on (may be null)
    SceneObject* time_object = nullptr;      // object the timeline transport bar acts on (may be null)
    Timeline* timeline = nullptr;            // the shared timeline, used instead when it is on
    const IdLabelResult* labels = nullptr;   // id labels of the lens (computed from the last hover)
    bool* reduced_ui = nullptr;              // the window shows only the 3D view (a button toggles it)
    const char* window_name = nullptr;       // the panel (several 3D views); null: "3D Viewport"
    bool* open = nullptr;                    // non-null: the panel has a close button
    View* view = nullptr;                    // what this view shows (legends, per-view coloring); null: everything visible
    bool parallax = false;                   // the parallax view is on (toolbar button)
    bool stereo = false;                     // stereo is on (toolbar button)
    bool headset = false;                    // VR is on (toolbar button)
    StereoPicture* stereo_picture = nullptr; // for both eyes, shown instead of the renderer's
    std::optional<stereo::Mix> glasses;      // the glasses it is mixed for: the color legends then match it
    bool other_picture = false;              // it shows something else than the camera sees: no labels, no clicks
    std::array<ImTextureID, 2> pictures{};   // shown side by side instead of the view (0: the view)
    float picture_aspect = 1.0f;             // of each of them
    ImVec2 picture_part{1.0f, 1.0f};         // of the textures (from the top left)
    bool resting = false;                    // the view is not drawn: nothing instead
    std::string caption;                     // at the bottom of the view (empty: none)
    bool frame_rate = true;                  // the status line shows the frame rate (not offscreen: no real frames)
};

// A left click into the 3D view (not a drag, not on an overlay widget).
struct ViewportClick
{
    Eigen::Vector2f pixel;    // in pixels of the viewport render target (origin top left)
    Eigen::Vector2f viewport; // render target size in pixels
    ClickModifiers modifiers; // Shift: toggle, Ctrl: one level up, B: cell blocks
};

struct ViewportPanelResult
{
    std::optional<ViewportClick> click;
    // Mouse over the 3D view (not over an overlay widget), in panel units
    // relative to its top left corner, with the panel size (for the id label lens).
    std::optional<Eigen::Vector2f> hover;
    Eigen::Vector2f view_size = Eigen::Vector2f::Zero();
    Eigen::Vector2f view_origin = Eigen::Vector2f::Zero(); // top left in ImGui screen coordinates
    float legend_strip = 0.0f; // width of the legend strip right of the view (screenshots include it)
    // Time step change requested from the timeline bar or keyboard shortcuts: (object, step), or
    // (0, step) for a step of the shared timeline.
    std::optional<std::pair<ObjectId, size_t>> set_time_step;
    // Lock range toggled from the timeline bar: (object, locked).
    std::optional<std::pair<ObjectId, bool>> set_lock_range;
    widgets::PanelKey key = widgets::PanelKey::None; // F, Ctrl+F, Shift+F, Ctrl+A, Delete (hovered / focused)
    bool focused = false;         // the panel has the focus: menus and settings act on this view
    float moved_out = 0.0f;       // steps of the mouse wheel with Shift: out of the display (parallax view, stereo)
    bool toggle_parallax = false; // toolbar button
    bool toggle_stereo = false;   // toolbar button
    bool toggle_headset = false;  // toolbar button
    bool open_file = false;       // empty-scene HUD: "Open..." clicked
    bool open_launcher = false;   // empty-scene HUD: "Quick Launch" clicked
};

// The "3D Viewport" panel: sizes the offscreen target to the panel and shows it,
// maps mouse input to the camera (LMB rotate, MMB pan, wheel zoom, F fit),
// reports left clicks for selection and draws the overlays: toolbar (camera
// presets, explode, coloring of the active object), color legends, frame time
// and the orientation triad (click an axis to look along it).
ViewportPanelResult draw_viewport_panel(ViewportRenderer& renderer, Camera& camera, RenderSettings& settings,
                                        const ViewportPanelState& state);

} // namespace mesh_tools::viewer

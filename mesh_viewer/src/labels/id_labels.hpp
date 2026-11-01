#pragma once

#include "core/topology/mesh_topology.hpp"
#include "render/mesh_geometry.hpp"
#include "scene/selection.hpp"

#include <Eigen/Dense>

#include <array>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

namespace mesh_tools::viewer
{

class Camera;
struct IdLabelSettings;

// What the labels need of one drawn object.
struct LabelSource
{
    std::shared_ptr<const MeshGeometry> geometry; // the displayed geometry (with its BVH)
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
    std::span<const uint8_t> visible_blocks;               // empty: all visible
    std::shared_ptr<const proc::MeshTopology> topology;    // null until built (only node ids then)
    std::shared_ptr<const std::vector<uint32_t>> face_ids; // render face -> topology face, null until built
    ObjectId object = 0;
};

// One label to draw, already placed and sized by the lens.
struct IdLabel
{
    Eigen::Vector2f anchor;   // screen position of the entity, in the units of IdLabelRequest::viewport
    Eigen::Vector2f position; // label box center (moved by the fish eye / to avoid overlaps)
    Eigen::Vector2f box;      // label box size (text plus padding)
    float padding = 0.0f;
    float size = 0.0f; // font size
    float alpha = 1.0f;
    proc::EntityKind kind = proc::EntityKind::Node;
    bool original = true; // entity of the file (false: induced face / edge)
    std::array<char, 40> text{};
};

struct IdLabelRequest
{
    const Camera* camera = nullptr;
    Eigen::Vector2f viewport; // size of the view (any unit, e.g. ImGui pixels)
    Eigen::Vector2f mouse;    // lens center in the same units (origin top left)
    std::span<const LabelSource> sources;
    float shrink = 1.0f; // exploded view shrink factor
    const IdLabelSettings* settings = nullptr;
    bool transparent = false; // surfaces see-through: no occlusion test
    float ui_scale = 1.0f;    // multiplies the px sizes of the settings
    // Label font metrics per unit of font size (monospaced pixel font), for the layout.
    float glyph_width = 0.6f;
    float glyph_height = 1.0f;
};

struct IdLabelResult
{
    std::vector<IdLabel> labels; // closest to the cursor first (drawing priority)
    bool waiting_for_topology = false;
    float magnification = 1.0f; // of the fish eye at the cursor
    double milliseconds = 0.0;
};

// The id labels of the lens around the mouse:
//   1. the mouse ray finds the surface point and the cell under the cursor (BVH),
//   2. the lens radius grows to cover the hovered cell when zoomed in,
//   3. the faces to label: those hit by a grid of rays inside the lens (about two
//      per element, capped; this is the occlusion test too), or with transparent
//      surfaces all faces of the cells near the lens center (BVH box query),
//   4. their nodes / edges / faces / elements become candidates, sized and faded
//      by their screen distance to the cursor; the hovered cell's entities first,
//      always (also those on its hidden side),
//   5. fish eye (adaptive to the element size on screen) and layout without overlaps.
// All work is bounded by the lens (ray / candidate / label caps), independent of the
// mesh size; nothing for the GPU but the text. Callers recompute only when an input
// changes (IdLabelCache).
IdLabelResult compute_id_labels(const IdLabelRequest& request);

// Remembers the inputs of the last compute_id_labels() so unchanged frames (mouse
// and camera still) reuse the labels instead of recomputing them.
class IdLabelCache
{
  public:
    // True if `request` differs from the last call's (and remembers it).
    bool changed(const IdLabelRequest& request);

  private:
    std::vector<float> m_numbers;
    std::vector<const void*> m_pointers;
    std::vector<uint8_t> m_blocks;
};

} // namespace mesh_tools::viewer

#pragma once

#include "core/topology/mesh_topology.hpp"
#include "render/face_geometry.hpp"
#include "scene/selection.hpp"

#include <Eigen/Dense>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace mesh_tools::viewer
{

class Camera;
struct IdLabelSettings;

// What the labels need of one drawn object.
struct LabelSource
{
    std::shared_ptr<const FaceGeometry> faces; // the displayed geometry (picking structure included)
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
    std::span<const uint8_t> visible_blocks;               // empty: all visible
    std::shared_ptr<const proc::MeshTopology> topology;    // null until built (only node ids then)
    std::shared_ptr<const std::vector<uint32_t>> face_ids; // render face -> topology face (if faces->needs_face_ids())
    ObjectId object = 0;
};

// One label, placed on its entity and sized. Coordinates are in the units of
// IdLabelRequest::viewport (origin top left). The shape tells the entity kind:
//   node     text inside a filled circle at the node
//   edge     text in a box at the edge midpoint, between two triangles whose
//            tips lie on the edge; all rotated along the edge (or the box
//            aligned with the screen: IdLabelSettings::edge_aligned)
//   face     text at the face center (optional background box)
struct IdLabel
{
    proc::EntityKind kind = proc::EntityKind::Node;
    bool original = true; // entity of the file (false: face / edge induced by an element)
    Eigen::Vector2f center = Eigen::Vector2f::Zero();
    Eigen::Vector2f text_size = Eigen::Vector2f::Zero();  // of the text at `font`
    float font = 0.0f;                                    // font size
    float alpha = 1.0f;                                   // opacity (fades at the lens cutoff)
    float radius = 0.0f;                                  // node: circle radius
    Eigen::Vector2f half_box = Eigen::Vector2f::Zero();   // edge / face: half size of the box (unrotated)
    Eigen::Vector2f axis{1.0f, 0.0f};                     // direction of the text (edge labels: along the edge)
    std::array<Eigen::Vector2f, 4> box{};                 // edge: corners of the (rotated) box
    std::array<std::array<Eigen::Vector2f, 3>, 2> tips{}; // edge: the two triangles (base corner, base corner, tip)
    std::array<char, 16> text{};
};

struct IdLabelRequest
{
    const Camera* camera = nullptr;
    Eigen::Vector2f viewport;              // size of the view (any unit, e.g. ImGui pixels)
    std::optional<Eigen::Vector2f> mouse;  // over the view: center of the lens (origin top left)
    std::span<const Eigen::Vector3f> pins; // pinned lenses: world points (stay on the mesh)
    std::span<const LabelSource> sources;
    float shrink = 1.0f; // exploded view shrink factor
    const IdLabelSettings* settings = nullptr;
    bool transparent = false; // surfaces see-through: no occlusion test
    float ui_scale = 1.0f;    // multiplies the px sizes of the settings
    // Label font metrics per unit of font size (monospaced pixel font).
    float glyph_width = 0.6f;
    float glyph_height = 1.0f;
};

struct IdLabelResult
{
    std::vector<IdLabel> labels;                // in priority order (closest to a lens center first)
    std::optional<Eigen::Vector3f> mouse_world; // surface point under the mouse (to pin a lens there)
    std::vector<Eigen::Vector2f> pin_screen;    // pinned lens centers on screen (visible ones)
    float radius = 0.0f;                        // lens radius used (request units)
    bool waiting_for_topology = false;
    double milliseconds = 0.0;
};

// The id labels of a frame:
//   1. regions: lenses (around the mouse and the pinned points, labels only
//      inside the lens radius) or the whole view (Scope::Everywhere),
//   2. visible faces: hit by a grid of rays over the regions (also the occlusion
//      test), or with transparent surfaces all faces near the lens centers,
//   3. their nodes / edges / faces become candidates; each gets the
//      largest font its shape fits into on screen (node circle within its
//      shortest edges, edge box between its nodes, face text inside the face),
//   4. the font is magnified at a lens center and shrinks towards the lens border
//      (border_scale); a label is shown only if readable there (the limit shrinks
//      the same way), so labels get smaller towards the border instead of vanishing,
//   5. closest to a lens center first, labels overlapping placed ones are dropped.
// Labels never move away from their entity. Work is bounded by ray / label caps.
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

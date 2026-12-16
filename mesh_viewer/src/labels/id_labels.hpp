#pragma once

#include "core/mesh_types.hpp"
#include "core/topology/mesh_topology.hpp"
#include "render/face_geometry.hpp"
#include "scene/selection.hpp"

#include <Eigen/Dense>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

class Camera;
struct IdLabelSettings;

// What the labels need of one drawn object.
struct LabelSource
{
    std::shared_ptr<const FaceGeometry> faces; // the displayed geometry (picking structure included)
    std::shared_ptr<const proc::Mesh64> mesh;  // source mesh (for whole-element inspection)
    Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
    std::span<const uint8_t> visible_blocks;               // empty: all visible
    std::shared_ptr<const proc::MeshTopology> topology;    // null until built (only node ids then)
    std::shared_ptr<const std::vector<uint32_t>> face_ids; // render face -> topology face (if faces->needs_face_ids())
    ObjectId object = 0;
};

// One label, placed on its entity. Coordinates are in IdLabelRequest::viewport units
// (origin top left).
struct IdLabel
{
    proc::EntityKind kind = proc::EntityKind::Node;
    bool original = true; // entity of the file (false: induced by a higher-dim element)
    bool surface = true;  // outer surface / hit face entity (false: interior / back entity of a 3D element)
    Eigen::Vector2f center = Eigen::Vector2f::Zero();
    Eigen::Vector2f anchor = Eigen::Vector2f::Zero(); // exact entity position on screen (when nudged)
    bool has_leader = false;                          // true if nudged away from anchor with a leader line
    Eigen::Vector2f text_size = Eigen::Vector2f::Zero();
    float font = 0.0f;
    float alpha = 1.0f;
    float radius = 0.0f;                                  // node: circle radius
    Eigen::Vector2f half_box = Eigen::Vector2f::Zero();   // edge / face / element: half size of the box
    Eigen::Vector2f axis{1.0f, 0.0f};                     // direction of the text (aligned edge labels)
    std::array<Eigen::Vector2f, 4> box{};                 // edge: corners of the box
    std::array<std::array<Eigen::Vector2f, 3>, 2> tips{}; // edge: optional pointer triangles along the edge
    bool has_tips = false;
    std::array<char, 16> text{};
};

// Compact structured readout for the hovered or primary selected element, useful even
// when zoomed out on tiny triangles and to distinguish the hit surface face from its
// owning 3D element.
struct InspectInfo
{
    std::string title;        // e.g. "Hover: Tetrahedron #412" or "Selected: Tetrahedron #412"
    std::string surface_face; // e.g. "Surface face #1891 (Triangle): nodes 102, 415, 418"
    std::string faces_line;   // e.g. "Element faces (4): 1891*  1892  1893  1894  (* surface)"
    std::string edges_line;   // e.g. "Element edges (6): 901  904  912  915  918  920"
    std::string nodes_line;   // e.g. "Element nodes (4): 102  415  418  882"
};

struct IdLabelRequest
{
    const Camera* camera = nullptr;
    Eigen::Vector2f viewport;             // size of the view (ImGui pixels)
    std::optional<Eigen::Vector2f> mouse; // over the view (only used in SelectionAndHover)
    std::span<const SelectionItem> selection;
    std::span<const LabelSource> sources;
    float shrink = 1.0f; // exploded view shrink factor
    const IdLabelSettings* settings = nullptr;
    bool transparent = false; // surfaces see-through: no occlusion test in Everywhere mode
    float ui_scale = 1.0f;    // multiplies the px sizes of the settings
    // Label font metrics per unit of font size (monospaced pixel font).
    float glyph_width = 0.6f;
    float glyph_height = 1.0f;
    // Text line height of the inspect card at the bottom of the view (0: none): magnified
    // label layouts keep clear of it.
    float inspect_line_height = 0.0f;
};

// Screen-space wireframe edge for highlighting the hovered surface face or whole element.
struct OverlayEdge
{
    Eigen::Vector2f a = Eigen::Vector2f::Zero();
    Eigen::Vector2f b = Eigen::Vector2f::Zero();
    bool surface = true;
};

struct IdLabelResult
{
    std::vector<IdLabel> labels;              // in priority order (highest priority first)
    std::vector<OverlayEdge> hover_wireframe; // edges of the hovered face or whole 3D element
    // Selected / hovered elements too small for their labels are labeled on a magnified copy
    // (same shape, scaled about their center): its edges, which the edge labels sit on.
    std::vector<OverlayEdge> magnified_edges;
    std::optional<InspectInfo> inspect;       // structured readout of hovered / selected element
    bool waiting_for_topology = false;
    double milliseconds = 0.0;
};

// Computes the ID labels for the current frame:
//   - SelectionAndHover / SelectionOnly: labels selected cells (whole 3D element,
//     distinguishing surface vs interior faces) and optionally the single face or
//     element under the mouse (1 ray cast, < 0.1 ms).
//   - Everywhere: camera-only zoomed-in labeling with screen-size culling, O(1)
//     spatial grid overlap checks, fixed font size, and deterministic depth order.
IdLabelResult compute_id_labels(const IdLabelRequest& request);

// Remembers the inputs of the last compute_id_labels() so unchanged frames reuse the
// result. In SelectionOnly and Everywhere modes, mouse motion never invalidates the cache.
class IdLabelCache
{
  public:
    bool changed(const IdLabelRequest& request);

  private:
    std::vector<float> m_numbers;
    std::vector<const void*> m_pointers;
    std::vector<uint8_t> m_blocks;
    std::vector<SelectionItem> m_selection;
    // Scratch buffers reused across frames so idle cache hits perform zero allocations.
    std::vector<float> m_tmp_numbers;
    std::vector<const void*> m_tmp_pointers;
    std::vector<uint8_t> m_tmp_blocks;
};

} // namespace mesh_tools::viewer

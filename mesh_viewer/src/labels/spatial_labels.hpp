#pragma once

#include "id_labels.hpp"

#include <Eigen/Dense>

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace mesh_tools::viewer
{

struct IdLabelSettings;

// ID labels for somebody who looks at the scene with both eyes and walks around in it: every label has a
// place in space instead of one on the screen (compute_id_labels()). Coordinates are those of the scene.
struct SpatialLabel
{
    proc::EntityKind kind = proc::EntityKind::Node;
    uint32_t id = 0;
    bool surface = true; // on the outer surface (false: inside)
    Eigen::Vector3d at = Eigen::Vector3d::Zero();
    double height = 0.0; // of the text
};

struct SpatialLine
{
    Eigen::Vector3d a = Eigen::Vector3d::Zero();
    Eigen::Vector3d b = Eigen::Vector3d::Zero();
    bool surface = true;
    bool over = false; // the mesh does not hide it: part of a magnified copy
};

struct SpatialLabels
{
    std::vector<SpatialLabel> labels;
    std::vector<SpatialLine> lines; // edges of the labeled elements
    bool waiting_for_topology = false;
};

struct SpatialLabelRequest
{
    // Something a hand points at or touches.
    struct Pointed
    {
        ObjectId object = 0;
        uint32_t face = 0; // of its FaceGeometry
    };
    std::span<const LabelSource> sources; // with the places where they are drawn
    std::span<const SelectionItem> selection;
    std::span<const Pointed> pointed;
    const IdLabelSettings* settings = nullptr;
    float shrink = 1.0f;                           // exploded view
    Eigen::Vector3d eye = Eigen::Vector3d::Zero(); // between the eyes of the viewer
    Eigen::Vector3d up = Eigen::Vector3d::UnitZ(); // in their room
    double text_angle = 0.022;                     // height of the text / distance
};

// Labels the selected elements and what is pointed at: the face or the whole element, as
// IdLabelSettings::hover_target says; with IdLabelSettings::Scope::Everywhere, the faces around it.
//
// The text looks equally large from everywhere. An element too small for its labels gets them on a
// magnified copy: as seen from the eye it lies around the element, like under a lens, but closer, in front
// of the surface. Copies that would cover each other move apart, with a line to where they belong.
SpatialLabels compute_spatial_labels(const SpatialLabelRequest& request);

} // namespace mesh_tools::viewer

#pragma once

#include "scene_hands.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <span>
#include <unordered_map>

namespace mesh_tools::viewer
{
struct DrawItem;
}

namespace mesh_tools::viewer::headset
{

// Finds what hands touch and point at in the scene as it is drawn: `items` in their own places, `parts`
// where the hands have moved some of them (SceneHands::parts()), `shrink` of the exploded view.
// The probe refers to `items` and `parts`. `center`, `radius`: of the scene. Leaves SceneProbe::parts empty.
SceneProbe make_probe(std::span<const DrawItem> items, const std::unordered_map<ObjectId, Eigen::Isometry3d>& parts,
                      float shrink, const Eigen::Vector3d& center, double radius);

} // namespace mesh_tools::viewer::headset

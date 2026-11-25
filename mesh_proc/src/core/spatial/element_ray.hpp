#pragma once

#include "core/topology/element_boundary.hpp"
#include "ray.hpp"

#include <Eigen/Dense>

#include <cstdint>
#include <optional>
#include <span>

namespace mesh_tools::proc::spatial
{

struct ElementFaceHit
{
    uint32_t face = 0; // local face (index into the face loops)
    float t = 0.0f;
};

// Closest intersection of a ray with the faces of one element, given its face
// loops (face_loops(type)) and the positions of its local nodes. Quads are split
// like triangulate_loop(), so a hit agrees with a triangulated rendering of the
// same element. Two-sided; nullopt if no face is hit within [t_min, t_max].
std::optional<ElementFaceHit> intersect_element_faces(const Ray& ray, std::span<const FaceLoop> faces,
                                                      std::span<const Eigen::Vector3f> nodes);

} // namespace mesh_tools::proc::spatial

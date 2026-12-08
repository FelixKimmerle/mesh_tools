#pragma once

// 2D geometry in screen space (pixels / any unit, y down) for placing labels:
// distances, centroids, overlap of oriented boxes.

#include <Eigen/Dense>

#include <span>

namespace mesh_tools::viewer
{

// Distance of p to the segment ab.
float segment_distance(const Eigen::Vector2f& p, const Eigen::Vector2f& a, const Eigen::Vector2f& b);

// Area centroid of a polygon (vertex average if degenerate).
Eigen::Vector2f polygon_centroid(std::span<const Eigen::Vector2f> p);

// Oriented rectangle: center, unit axis of its x extent, half extents.
struct Obb
{
    Eigen::Vector2f center;
    Eigen::Vector2f axis;
    Eigen::Vector2f half;
};

// Separating axis test of two oriented rectangles.
bool intersect(const Obb& a, const Obb& b);

} // namespace mesh_tools::viewer

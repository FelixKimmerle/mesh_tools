#pragma once

// 2D geometry in screen space (pixels / any unit, y down) for placing labels:
// distances, clipping to the view rectangle, centroids, overlap of rotated boxes.

#include <Eigen/Dense>

#include <span>
#include <vector>

namespace mesh_tools::viewer
{

// Distance of p to the segment ab.
float segment_distance(const Eigen::Vector2f& p, const Eigen::Vector2f& a, const Eigen::Vector2f& b);

// Clips a polygon to the rectangle [0, size] (Sutherland-Hodgman).
std::vector<Eigen::Vector2f> clip_polygon(std::span<const Eigen::Vector2f> polygon, const Eigen::Vector2f& size);

// Area centroid of a polygon (vertex average if degenerate).
Eigen::Vector2f polygon_centroid(std::span<const Eigen::Vector2f> p);

// Point in polygon (even-odd rule).
bool inside_polygon(const Eigen::Vector2f& q, std::span<const Eigen::Vector2f> p);

// Clips the segment ab to the rectangle [0, size] (Liang-Barsky); false if outside.
bool clip_segment(Eigen::Vector2f& a, Eigen::Vector2f& b, const Eigen::Vector2f& size);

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

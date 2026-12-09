#pragma once

namespace mesh_tools::bem
{
// Quadrature orders, as Gauss points per direction. A pair of cells is "far" if the
// distance of their centers is >= far_ratio * (larger diameter), "near" below
// near_ratio, "mid" in between. Pairs sharing a vertex use the singular rules.
struct QuadOptions
{
    int far = 3;
    int mid = 4;
    int near = 6;
    int singular = 5;    // Sauter–Schwab, per direction of the 4D cube (3D)
    int singular_2d = 6; // graded rules for segments
    double far_ratio = 3.0;
    double near_ratio = 1.5;
};
} // namespace mesh_tools::bem

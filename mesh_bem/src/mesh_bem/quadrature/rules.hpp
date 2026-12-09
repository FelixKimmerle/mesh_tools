#pragma once
// Quadrature rules on the reference cells and the singular (Sauter–Schwab / Duffy)
// rules for pairs of cells.
//
// Reference cells (used everywhere in mesh_bem):
//   segment  [0,1]                       vertices 0, 1
//   triangle {x,y >= 0, x + y <= 1}      vertices (0,0) (1,0) (0,1)
//   quad     [0,1]^2                     vertices (0,0) (1,0) (1,1) (0,1)  (VTK / cyclic order)
//
// All rules are built once and cached (thread-safe function-local statics).
#include <mesh_bem/core/vec.hpp>

#include <vector>

namespace mesh_tools::bem::quad
{

struct Rule1D
{
    std::vector<double> x, w;
    size_t size() const
    {
        return x.size();
    }
};

struct Rule2D
{
    std::vector<Vec2> x;
    std::vector<double> w;
    size_t size() const
    {
        return x.size();
    }
};

// A rule for a pair of 2D reference coordinates (xhat on the test cell, yhat on the
// trial cell), produced by the singular transformations.
struct PairRule2D
{
    std::vector<Vec2> x, y;
    std::vector<double> w;
    size_t size() const
    {
        return w.size();
    }
};

struct PairRule1D
{
    std::vector<double> x, y, w;
    size_t size() const
    {
        return w.size();
    }
};

// Gauss–Legendre with n points on [0,1] (exact for degree 2n-1).
const Rule1D& gauss_legendre(int n);

// Composite Gauss rule on [0,1] geometrically graded towards 0: intervals
// [s^(k+1), s^k], k < levels, plus [0, s^levels]; n - k points on interval k (hp).  Integrates
// functions with algebraic / logarithmic singularities at 0 exponentially well (hp).
const Rule1D& graded_gauss(int n, int levels, double sigma = 0.15);

// Rule exact for polynomials of total degree <= `degree` on the reference triangle.
// Low degrees are symmetric rules (1, 3, 6, 7 points), higher ones collapsed Gauss.
const Rule2D& triangle(int degree);
// Tensor Gauss with n x n points on the unit square.
const Rule2D& square(int n);
// Gauss–Legendre with n points on [0,1], stored as 2D points (x, 0): lets segments use
// the same code paths as triangles and quads.
const Rule2D& segment(int n);

// Sauter–Schwab rules for two triangles, in the standard reference triangle.
// The cells must be numbered such that
//   coincident: the same cell,
//   edge:       local vertices 0 and 1 of both cells are the same points
//               (x(0,0) = y(0,0), x(1,0) = y(1,0)),
//   vertex:     local vertex 0 of both cells is the same point.
// n: Gauss points per direction of the 4D cube.
enum class Adjacency
{
    Regular = 0,
    Vertex = 1,
    Edge = 2,
    Coincident = 3
};
const PairRule2D& sauter_schwab_triangle(Adjacency a, int n);

// Rules for pairs of segments with a log / 1/r type singularity:
//   coincident: the same segment,
//   vertex:     x(0) = y(0).
const PairRule1D& segment_pair(Adjacency a, int n);

} // namespace mesh_tools::bem::quad

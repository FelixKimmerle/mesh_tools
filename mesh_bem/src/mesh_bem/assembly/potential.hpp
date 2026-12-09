#pragma once
// Layer potentials evaluated at points off the boundary:
//
//   single layer   (S t)(x) = int_Gamma G(x, y) t(y) ds_y
//   double layer   (D u)(x) = int_Gamma dG/dn_y(x, y) u(y) ds_y
//
// They give the solution anywhere in a domain through the representation formula
//   u(x) = S(dn u)(x) - D(u)(x)       (x inside the domain, n its outward normal)
// Points close to the boundary are handled by adaptive subdivision of the cells.
#include <mesh_bem/assembly/evaluator.hpp>

namespace mesh_tools::bem
{

enum class PotentialKind
{
    SingleLayer,
    DoubleLayer
};

struct PotentialSpec
{
    PotentialKind kind = PotentialKind::SingleLayer;
    KernelKind kernel = KernelKind::Laplace;
    cplx k = 0;
    int max_depth = 5; // subdivision depth for points near the surface
};

// values at the points; `coeffs` are the coefficients in `space` (scalar spaces only)
std::vector<cplx> evaluate_potential(const PotentialSpec& spec, const Space& space, const std::vector<cplx>& coeffs,
                                     const std::vector<Vec3>& points);

// Vector valued potentials at points off the boundary (x - y never zero):
//   VectorSingleLayer      int G(x, y) phi(y) ds_y            (RWG coefficients)
//   CurlVectorSingleLayer  curl_x of it = int grad_x G x phi(y) ds_y
//   GradientSingleLayer    grad_x int G(x, y) f(y) ds_y        (P0 / P1 coefficients)
// These are the building blocks of the field evaluation (H, B, A, E) of the solvers.
enum class VectorPotentialKind
{
    VectorSingleLayer,
    CurlVectorSingleLayer,
    GradientSingleLayer
};
std::vector<CVec3> evaluate_vector_potential(VectorPotentialKind kind, KernelKind kernel, cplx k, const Space& space,
                                             const std::vector<cplx>& coeffs, const std::vector<Vec3>& points,
                                             int max_depth = 8);

// Line functionals of the Laplace vector potentials of an RWG field phi_j:
//   sl[j]   = sum_p dl_p . int G(x_p, y) phi_j(y) dy
//   curl[j] = sum_p dl_p . int grad_x G(x_p, y) x phi_j(y) dy
// (x_p quadrature points of a curve off the surface, dl_p = weight * tangent).
struct RwgLineFunctionals
{
    std::vector<double> sl, curl;
};
RwgLineFunctionals rwg_line_functionals(const Space& rwg, const std::vector<Vec3>& points, const std::vector<Vec3>& dl,
                                        int max_depth = 12);

} // namespace mesh_tools::bem

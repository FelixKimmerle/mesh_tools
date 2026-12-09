#pragma once
// Fast evaluation of several layer potentials at many points off the surface.
//
// Field evaluation (H, B, A, E at the points of a plane or a volume grid) needs, for M
// points and a surface with N quadrature points, sums of the form
//
//     u(x_i) = sum_j K(x_i, y_j) rho_j ,     i = 1..M,  j = 1..N,
//
// which cost O(M N) when done directly. Three ideas make it fast:
//
//  1. One pass for all potentials. Every potential of the solvers is built from four
//     scalar kernels of d = x - y:  G  and  G'(r)/r * d_c  (c = 1, 2, 3):
//        single layer          int G f                       (kernel G)
//        normal single layer   int G f n_y                   (kernel G, vector result)
//        double layer          int dG/dn_y u = -int G'/r (d . n_y) u
//        vector single layer   int G phi                    (kernel G)
//        curl of it            int grad_x G x phi            (G'/r * d, crossed with phi)
//        gradient single layer int grad_x G f                (G'/r * d)
//     The densities rho_j (basis function values times weights) of all requested
//     potentials are columns of one matrix D, and the four kernel matrices are applied to
//     it together: each kernel value is computed once for all of them.
//  2. Far field by ACA. Points and quadrature points are clustered; a block of point
//     cluster x source cluster that is admissible (min diam <= eta dist) is approximated
//     by ACA as U V^T and applied as U (V^T D) without being stored: O(k (m + n)) instead
//     of O(m n). The matrix is applied once only, so nothing is kept in memory.
//  3. Near field exact. Quadrature with one fixed rule per cell is only accurate for
//     points more than ~4 cell diameters away. For the few (point, cell) pairs closer than
//     that, the fixed-rule contribution is subtracted and the adaptive quadrature of
//     potential.cpp added: the result equals the direct adaptive evaluation up to the ACA
//     tolerance.
#include <mesh_bem/assembly/potential.hpp>

namespace mesh_tools::bem
{

enum class FieldPotential
{
    SingleLayer,           // scalar (component 0 of the result): P0 / P1 coefficients
    DoubleLayer,           // scalar (component 0 of the result): P0 / P1 coefficients
    VectorSingleLayer,     // RWG coefficients
    CurlVectorSingleLayer, // RWG coefficients
    GradientSingleLayer,   // P0 / P1 coefficients
    NormalSingleLayer      // int G f n_y: P0 / P1 coefficients, vector result
};

// One potential: kind, the space and its coefficients (not copied: must outlive the call).
// All terms of one call must live on the same mesh.
struct PotentialTerm
{
    FieldPotential kind;
    const Space* space;
    const std::vector<cplx>* coeffs;
};

struct FastPotentialOptions
{
    bool fast = true;  // false: every block evaluated directly (reference, for tests)
    double eps = 1e-7; // ACA accuracy per block (relative)
    double eta = 2.0;  // admissibility min(diam) <= eta * dist
    int leaf_size = 64;
    int aca_min_size = 24; // smaller admissible blocks are evaluated directly
    int max_depth = 8;     // subdivision depth of the near-field quadrature
};

// result[t][i]: potential of term t at point i (points must be off the surface); scalar
// potentials in component 0
std::vector<std::vector<CVec3>> evaluate_vector_potentials(KernelKind kernel, cplx k,
                                                           const std::vector<PotentialTerm>& terms,
                                                           const std::vector<Vec3>& points,
                                                           const FastPotentialOptions& opt = {});

} // namespace mesh_tools::bem

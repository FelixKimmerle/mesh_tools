// Example 2 (introductory): capacitance of a sphere and a cube - Laplace, first kind
// ===================================================================================
//
// Physics
//   A conductor at potential u = 1 in free space carries a surface charge sigma; its total
//   charge is the capacitance C (in units of epsilon_0). The same mathematics describes the
//   Newtonian potential of a mass distribution, the steady heat flow from a body at fixed
//   temperature, the hydrodynamic added mass and, in biology, the diffusion-limited
//   reaction rate of a sphere (Smoluchowski).
//
// PDE (exterior Dirichlet problem)
//   -Laplace u = 0 outside the body,  u = 1 on the surface,  u -> 0 at infinity.
//
// Boundary integral equation
//   Represent u by a single layer potential with density sigma (= the charge density /
//   epsilon_0): u(x) = int_Gamma G(x, y) sigma(y) ds_y, G = 1/(4 pi |x - y|). Its trace
//   gives the first kind equation  V sigma = 1  on Gamma.
//
// Discretisation
//   sigma piecewise constant (P0), Galerkin: V_ij = int_Ti int_Tj G, right hand side
//   f_i = |T_i|. Dense LU. C = 4 pi epsilon_0 * (sum_i sigma_i |T_i|) / (4 pi).
//
// Reference values (in units of 4 pi epsilon_0 L):
//   sphere of radius 1:  C = 1 (exact)
//   unit cube (side 1):  C = 0.6606785 (Hwang & Mascagni, J. Appl. Phys. 95, 2004)
#include <mesh_bem/assembly/evaluator.hpp>
#include <mesh_bem/mesh/generators.hpp>

#include <cstdio>

using namespace mesh_tools::bem;

static double capacitance(const Mesh& geometry)
{
    auto mesh = std::make_shared<Mesh>(geometry);
    auto p0 = make_space(mesh, SpaceKind::P0);
    const Matrix<double> V = make_real_operator({.op = OperatorKind::SingleLayer}, p0, p0)->dense();
    std::vector<double> rhs(p0->ndofs);
    for (int i = 0; i < p0->ndofs; ++i)
    {
        rhs[i] = cell_measure(*mesh, p0->parent_id[i]); // <1, phi_i>
    }
    const std::vector<double> sigma = lu_factor(V).solve(std::span<const double>(rhs));
    double charge = 0;
    for (int i = 0; i < p0->ndofs; ++i)
    {
        charge += sigma[i] * rhs[i];
    }
    return charge / (4 * pi);
}

int main()
{
    std::printf("sphere (exact 1):\n");
    for (int level = 1; level <= 4; ++level)
    {
        const Mesh sphere = gen::icosphere(1.0, level);
        std::printf("  %5zu triangles: C = %.6f\n", sphere.num_cells(), capacitance(sphere));
    }
    // the charge density of a cube is singular at edges and corners: convergence is slower
    std::printf("unit cube (reference 0.6606785):\n");
    for (int n : {4, 8, 16})
    {
        const Mesh cube = gen::box(vec3(0, 0, 0), vec3(1, 1, 1), n, n, n);
        std::printf("  %5zu quads:     C = %.6f\n", cube.num_cells(), capacitance(cube));
    }
    return 0;
}

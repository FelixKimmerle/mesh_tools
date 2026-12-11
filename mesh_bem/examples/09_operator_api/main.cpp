// Example 9: the operator-level API from C++ (matrices out, your own formulation in)
// ===================================================================================
//
// What it does
//   Builds the matrices of two small formulations with mesh_bem/api/operators.hpp and solves
//   them with Eigen, outside the library's solvers:
//     1. the capacitance of a sphere: V sigma = 1 (Dirichlet problem, first kind equation);
//        exact total charge 4 pi R (with G = 1 / (4 pi r), i.e. eps0 = 1);
//     2. the discrete de Rham sequence on the surface: D T = 0 (divergence of rotated
//        gradients), and the cohomology fields of a torus (closed, not gradients).
//
// Why it matters
//   Custom boundary element formulations (potential, wave, or eddy-current block systems) can be
//   assembled directly from these pieces: single / double layers with Laplace or Helmholtz kernels,
//   Maxwell operators on RWG, gradient / divergence matrices and handle fields. Python: mesh_bem.Surface, assemble, ...
#include <mesh_bem/api/eigen.hpp>
#include <mesh_bem/mesh/generators.hpp>

#include <cmath>
#include <cstdio>

using namespace mesh_tools::bem;

int main()
{
    // 1. capacitance of a sphere
    const double R = 0.5;
    auto sphere = std::make_shared<Mesh>(gen::icosphere(R, 3));
    auto topo = std::make_shared<Topology>(build_topology(*sphere));
    auto p0 = make_space(sphere, SpaceKind::P0, {}, topo);
    const Eigen::MatrixXcd V = to_eigen(assemble_dense(OperatorKind::SingleLayer, p0, p0));
    const auto a = basis_integrals(*p0);
    Eigen::VectorXcd rhs(p0->ndofs);
    for (int i = 0; i < p0->ndofs; ++i)
    {
        rhs[i] = a[i]; // <1, phi_i>
    }
    const Eigen::VectorXcd sigma = V.partialPivLu().solve(rhs);
    cplx charge = 0;
    for (int i = 0; i < p0->ndofs; ++i)
    {
        charge += sigma[i] * a[i];
    }
    std::printf("sphere R = %.2f, %d cells: charge %.6f, exact %.6f (error %.2e)\n", R, p0->ndofs, charge.real(),
                4 * M_PI * R, std::abs(charge.real() / (4 * M_PI * R) - 1));

    // 2. sequence and cohomology on a torus
    auto torus_mesh = std::make_shared<Mesh>(gen::torus(1.0, 0.3, 32, 12));
    auto t = std::make_shared<Topology>(build_topology(*torus_mesh));
    auto P0 = make_space(torus_mesh, SpaceKind::P0, {}, t);
    auto P1 = make_space(torus_mesh, SpaceKind::P1, {}, t);
    auto RWG = make_space(torus_mesh, SpaceKind::RWG, {}, t);
    const Eigen::SparseMatrix<double> T = to_eigen(gradient_matrix(*P1, *RWG));
    const Eigen::SparseMatrix<double> D = to_eigen(divergence_matrix(*RWG, *P0));
    const Eigen::SparseMatrix<double> DT = D * T;
    std::printf("torus: %d P1, %d RWG, %d P0 dofs;  |D T| = %.1e\n", P1->ndofs, RWG->ndofs, P0->ndofs,
                DT.norm());
    const auto Z = handle_fields(*RWG);
    for (size_t k = 0; k < Z.size(); ++k)
    {
        const Eigen::Map<const Eigen::VectorXd> z(Z[k].data(), RWG->ndofs);
        // closed (no circulation around a cell) but not a gradient: the least-squares
        // gradient fit leaves a residual
        const Eigen::VectorXd fit = Eigen::SparseQR<Eigen::SparseMatrix<double>, Eigen::COLAMDOrdering<int>>(T).solve(z);
        std::printf("handle field %zu: |D z| = %.1e,  |z - T fit| / |z| = %.2f\n", k, (D * z).norm(),
                    (z - T * fit).norm() / z.norm());
    }
    return 0;
}

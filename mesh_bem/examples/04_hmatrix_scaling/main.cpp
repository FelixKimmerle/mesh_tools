// Example 4 (intermediate): why fast BEM - H-matrices with ACA, time and memory
// ==============================================================================
//
// Boundary element matrices are dense: N unknowns need N^2 entries. For N = 10^5 that is
// 80 GB in double precision. Far apart groups of unknowns interact through a smooth
// kernel, so those matrix blocks have low numerical rank. The H-matrix stores them as
// U V^T (found by Adaptive Cross Approximation from a few rows / columns), giving
// O(N log N) storage and matrix-vector products.
//
// This example builds the Laplace single layer operator on refined spheres and prints the
// assembly time, the compression (stored entries / N^2), the memory (also process RSS from
// the profiler) and the accuracy of a matrix-vector product against the dense matrix for
// the smaller cases. Expect the compression to fall roughly like log(N)/N.
#include <mesh_bem/core/profile.hpp>
#include <mesh_bem/hmatrix/hmatrix.hpp>
#include <mesh_bem/mesh/generators.hpp>

#include <chrono>
#include <cstdio>
#include <random>

using namespace mesh_tools::bem;

int main()
{
    std::printf("%8s %10s %12s %10s %10s %12s\n", "N", "assembly s", "compression", "memory MB", "max rank",
                "matvec err");
    for (int level = 3; level <= 5; ++level)
    {
        auto mesh = std::make_shared<Mesh>(gen::icosphere(1.0, level));
        auto p0 = make_space(mesh, SpaceKind::P0);
        auto op = make_real_operator({.op = OperatorKind::SingleLayer}, p0, p0);
        const HMatrix<double> H(op, {.eta = 2.0, .eps = 1e-6});
        double error = -1;
        if (p0->ndofs <= 6000)
        {
            const Matrix<double> D = op->dense();
            std::mt19937 rng(1);
            std::normal_distribution<double> normal;
            std::vector<double> x(p0->ndofs), y_dense(p0->ndofs), y_h(p0->ndofs);
            for (auto& v : x)
            {
                v = normal(rng);
            }
            gemv(D, x.data(), y_dense.data());
            H.apply(x.data(), y_h.data());
            double e = 0, n = 0;
            for (int i = 0; i < p0->ndofs; ++i)
            {
                e += (y_dense[i] - y_h[i]) * (y_dense[i] - y_h[i]);
                n += y_dense[i] * y_dense[i];
            }
            error = std::sqrt(e / n);
        }
        std::printf("%8d %10.2f %12.4f %10.1f %10d %12.2e\n", p0->ndofs, H.stats().assembly_seconds,
                    H.stats().compression, H.stats().bytes / 1048576.0, H.stats().max_rank, error);
    }
    std::printf("\n%s", profile::report().c_str());
    return 0;
}

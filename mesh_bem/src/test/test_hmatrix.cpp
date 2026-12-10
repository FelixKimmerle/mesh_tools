#include "test.hpp"

#include <mesh_bem/hmatrix/hmatrix.hpp>
#include <mesh_bem/linalg/gmres.hpp>
#include <mesh_bem/mesh/generators.hpp>

#include <random>

using namespace mesh_tools::bem;

template <class T> static double rel_matvec_error(const Evaluator<T>& op, const HMatrix<T>& H)
{
    const auto D = op.dense();
    std::mt19937 rng(1);
    std::normal_distribution<double> nd;
    std::vector<T> x(op.cols()), y1(op.rows()), y2(op.rows());
    for (auto& v : x)
    {
        v = T(nd(rng));
    }
    gemv(D, x.data(), y1.data());
    H.apply(x.data(), y2.data());
    double e = 0, n = 0;
    for (int i = 0; i < op.rows(); ++i)
    {
        e += abs2(y1[i] - y2[i]), n += abs2(y1[i]);
    }
    return std::sqrt(e / n);
}

SLOW_TEST(hmatrix_laplace_sphere)
{
    auto mesh = std::make_shared<Mesh>(gen::icosphere(1.0, 4)); // 5120 triangles
    auto p0 = make_space(mesh, SpaceKind::P0);
    auto p1 = make_space(mesh, SpaceKind::P1);
    for (auto [te, tr, op] :
         {std::tuple{p0, p0, OperatorKind::SingleLayer}, std::tuple{p0, p1, OperatorKind::DoubleLayer},
          std::tuple{p1, p1, OperatorKind::Hypersingular}})
    {
        auto e = make_real_operator({.op = op}, te, tr);
        HMatrix<double> H(e, {.eps = 1e-6});
        const double err = rel_matvec_error(*e, H);
        std::printf("    %-14s %5d x %5d: compression %.3f, blocks %d dense / %d low rank (max rank %d), %.2fs, "
                    "matvec error %.2e\n",
                    to_string(op).c_str(), H.rows(), H.cols(), H.stats().compression, H.stats().dense_blocks,
                    H.stats().lowrank_blocks, H.stats().max_rank, H.stats().assembly_seconds, err);
        CHECK(err < 1e-5);
        CHECK(H.stats().compression < 0.6);
    }
}

TEST(hmatrix_helmholtz_gmres)
{
    // exterior-ish test: solve V q = f with GMRES on the H-matrix and compare with dense LU
    auto mesh = std::make_shared<Mesh>(gen::cubesphere(1.0, 12, true));
    auto p0 = make_space(mesh, SpaceKind::P0);
    auto e = make_complex_operator({.op = OperatorKind::SingleLayer, .kernel = KernelKind::Helmholtz, .k = cplx(3, 1)},
                                   p0, p0);
    auto H = std::make_shared<HMatrix<cplx>>(e, HMatrixOptions{.eps = 1e-7});
    std::vector<cplx> b(p0->ndofs);
    for (int i = 0; i < p0->ndofs; ++i)
    {
        b[i] = std::exp(cplx(0, 2) * p0->dof_points[i][0]);
    }
    std::vector<cplx> x;
    const auto res = gmres(*hmatrix_operator<cplx>(H), b, x, {.tol = 1e-9});
    const auto lu = lu_factor(e->dense());
    const auto xd = lu.solve(std::span<const cplx>(b));
    double err = 0, n = 0;
    for (size_t i = 0; i < x.size(); ++i)
    {
        err += std::norm(x[i] - xd[i]), n += std::norm(xd[i]);
    }
    std::printf("    gmres %d its, |x_H - x_LU| / |x| = %.2e, compression %.3f err matvec %.2e\n", res.iterations,
                std::sqrt(err / n), H->stats().compression, rel_matvec_error(*e, *H));
    CHECK(res.converged);
    CHECK(std::sqrt(err / n) < 1e-5);
}

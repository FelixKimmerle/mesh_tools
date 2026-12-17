// mesh_bem_bench: timings and memory of the expensive steps, for tracking performance.
//
//   mesh_bem_bench            all cases
//   mesh_bem_bench quick      small sizes only
//
// Prints one line per case (and the profiler table at the end).
#include <mesh_bem/core/profile.hpp>
#include <mesh_bem/hmatrix/hmatrix.hpp>
#include <mesh_bem/linalg/gmres.hpp>
#include <mesh_bem/mesh/generators.hpp>
#include <mesh_bem/drivers/transmission_stf.hpp>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <mesh_bem/core/omp.hpp>

using namespace mesh_tools::bem;

namespace
{
double seconds_since(std::chrono::steady_clock::time_point t0)
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}

void bench_operator(const char* name, OperatorKind kind, SpaceKind test, SpaceKind trial, int level, bool dense_too)
{
    auto mesh = std::make_shared<Mesh>(gen::icosphere(1.0, level));
    auto topology = std::make_shared<Topology>(build_topology(*mesh));
    auto test_space = make_space(mesh, test, {}, topology);
    auto trial_space = make_space(mesh, trial, {}, topology);
    auto op = make_real_operator({.op = kind}, test_space, trial_space);
    double dense_seconds = -1;
    if (dense_too)
    {
        const auto t0 = std::chrono::steady_clock::now();
        const Matrix<double> D = op->dense();
        dense_seconds = seconds_since(t0);
    }
    const auto t1 = std::chrono::steady_clock::now();
    const HMatrix<double> H(op, {.eps = 1e-6});
    const double h_seconds = seconds_since(t1);
    std::vector<double> x(H.cols(), 1.0), y(H.rows());
    const auto t2 = std::chrono::steady_clock::now();
    for (int k = 0; k < 10; ++k)
    {
        H.apply(x.data(), y.data());
    }
    const double mv = seconds_since(t2) / 10;
    std::printf("%-22s %7d x %-7d dense %7.2fs  H %7.2fs  comp %.3f  %8.1f MB  rank %3d  matvec %.4fs\n", name,
                H.rows(), H.cols(), dense_seconds, h_seconds, H.stats().compression, H.stats().bytes / 1048576.0,
                H.stats().max_rank, mv);
}

void bench_dense_lu(int n)
{
    Matrix<cplx> A(n, n);
    for (int j = 0; j < n; ++j)
    {
        for (int i = 0; i < n; ++i)
        {
            A(i, j) = cplx(std::sin(0.37 * i + 1.3 * j), std::cos(0.11 * i * j)) / double(n) + (i == j ? 2.0 : 0.0);
        }
    }
    std::vector<cplx> b(n, 1.0);
    const auto t0 = std::chrono::steady_clock::now();
    const auto lu = lu_factor(A);
    const double factor_seconds = seconds_since(t0);
    const auto x = lu.solve(std::span<const cplx>(b));
    std::vector<cplx> r(n);
    gemv(A, x.data(), r.data());
    double residual = 0;
    for (int i = 0; i < n; ++i)
    {
        residual = std::max(residual, std::abs(r[i] - b[i]));
    }
    std::printf("dense complex LU %6d: %7.2fs (%6.1f GFlop/s), residual %.1e\n", n, factor_seconds,
                8.0 / 3.0 * double(n) * n * n / factor_seconds * 1e-9, residual);
}

void bench_transmission(int level, const char* preconditioner)
{
    auto mesh = std::make_shared<Mesh>(gen::icosphere(1.0, level));
    const std::vector<TransmissionDomain> domains = {{.id = 0, .alpha = 1.0, .k = cplx(2, 0.3)},
                                                     {.id = 1, .alpha = 4.0, .k = cplx(3, 0.5)}};
    const Excitation ex{0, [](const Vec3& x) { return std::exp(cplx(0, 2) * x[0]); },
                        [](const Vec3& x) { return CVec3{{cplx(0, 2) * std::exp(cplx(0, 2) * x[0]), 0.0, 0.0}}; }};
    SolverOptions opt;
    opt.hmatrix = true;
    opt.gopt.tol = 1e-8;
    opt.preconditioner = preconditioner;
    const auto t0 = std::chrono::steady_clock::now();
    const auto r = transmission_stf(mesh, domains, {ex}, {opt});
    std::printf(
        "transmission %-6s %7d unknowns: assembly %6.2fs, solve %6.2fs (%4d GMRES its, residual %.1e), total %.2fs\n",
        preconditioner, r.unknowns, r.assembly_seconds, r.solve_seconds, r.iterations, r.residual, seconds_since(t0));
}
} // namespace

int main(int argc, char** argv)
{
    const bool quick = argc > 1 && std::strcmp(argv[1], "quick") == 0;
    std::printf("threads: %d\n", omp_get_max_threads());
    bench_dense_lu(quick ? 1500 : 4000);
    const int max_level = quick ? 4 : 5;
    for (int level = 3; level <= max_level; ++level)
    {
        bench_operator("single layer P0", OperatorKind::SingleLayer, SpaceKind::P0, SpaceKind::P0, level, level <= 4);
        bench_operator("double layer P0xP1", OperatorKind::DoubleLayer, SpaceKind::P0, SpaceKind::P1, level,
                       level <= 4);
        bench_operator("hypersingular P1", OperatorKind::Hypersingular, SpaceKind::P1, SpaceKind::P1, level,
                       level <= 4);
    }
    for (int level = 3; level <= (quick ? 3 : 4); ++level)
    {
        for (const char* p : {"none", "ilu"})
        {
            bench_transmission(level, p);
        }
    }
    std::printf("\n%s", profile::report().c_str());
    return 0;
}

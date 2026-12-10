// GPU offload: the GPU integrates separated pairs of cells with the same quadrature as the
// CPU, so local matrices must agree to round-off. Skipped without a GPU.
#include "test.hpp"

#include <mesh_bem/assembly/evaluator.hpp>
#include <mesh_bem/gpu/gpu.hpp>
#include <mesh_bem/hmatrix/hmatrix.hpp>
#include <mesh_bem/kernel/kernels.hpp>
#include <mesh_bem/mesh/generators.hpp>

#include <random>

using namespace mesh_tools::bem;

namespace
{
// largest |GPU - CPU| over all entries, relative to the largest entry
template <class T> double max_relative_difference(const Evaluator<T>& op, const std::vector<SlotPair>& pairs)
{
    std::vector<T> batched(pairs.size() * local_matrix_capacity);
    op.local_matrices(pairs, batched.data());
    const Space& te = op.test_space();
    const Space& tr = op.trial_space();
    double diff = 0, scale = 0;
    for (size_t k = 0; k < pairs.size(); ++k)
    {
        T single[local_matrix_capacity];
        op.local_matrix(pairs[k].test, pairs[k].trial, single);
        const int entries = te.nlocal(pairs[k].test) * tr.nlocal(pairs[k].trial);
        for (int e = 0; e < entries; ++e)
        {
            diff = std::max(diff, std::abs(batched[k * local_matrix_capacity + e] - single[e]));
            scale = std::max(scale, std::abs(single[e]));
        }
    }
    return diff / scale;
}

// every 10th test cell against all trial cells: far, mid, near and touching pairs
std::vector<SlotPair> sample_pairs(const Space& te, const Space& tr)
{
    std::vector<SlotPair> pairs;
    for (int a = 0; a < int(te.cells.size()); a += 10)
    {
        for (int b = 0; b < int(tr.cells.size()); ++b)
        {
            pairs.push_back({a, b});
        }
    }
    return pairs;
}
} // namespace

SLOW_TEST(gpu_local_matrices_match_cpu)
{
    std::printf("    device: %s\n", gpu::device_info().c_str());
    if (!gpu::enabled())
    {
        std::printf("    no GPU: skipped\n");
        return;
    }
    auto mesh = std::make_shared<Mesh>(gen::icosphere(0.05, 3)); // 1280 triangles
    auto p0 = make_space(mesh, SpaceKind::P0);
    auto p1 = make_space(mesh, SpaceKind::P1);
    auto rwg = make_space(mesh, SpaceKind::RWG);
    // eddy current wave number (skin depth 5 mm on a 5 cm sphere) and an oscillating one
    const cplx k_eddy = wavenumber_from_k2(cplx(0, -1.0 / (0.005 * 0.005) * 2));
    const cplx k_wave = cplx(30, 5);
    struct Case
    {
        OperatorKind op;
        KernelKind kernel;
        cplx k;
        SpacePtr test, trial;
        const char* name;
    };
    const std::vector<Case> cases = {
        {OperatorKind::SingleLayer, KernelKind::Laplace, 0, p0, p0, "Laplace SL P0xP0"},
        {OperatorKind::DoubleLayer, KernelKind::Laplace, 0, p0, p1, "Laplace DL P0xP1"},
        {OperatorKind::AdjointDoubleLayer, KernelKind::Laplace, 0, p1, p0, "Laplace ADL P1xP0"},
        {OperatorKind::Hypersingular, KernelKind::Laplace, 0, p1, p1, "Laplace HS P1xP1"},
        {OperatorKind::SingleLayer, KernelKind::Helmholtz, k_eddy, p1, p1, "Helmholtz SL P1xP1 (eddy)"},
        {OperatorKind::DoubleLayer, KernelKind::Helmholtz, k_wave, p0, p1, "Helmholtz DL P0xP1"},
        {OperatorKind::AdjointDoubleLayer, KernelKind::Helmholtz, k_wave, p1, p0, "Helmholtz ADL P1xP0"},
        {OperatorKind::Hypersingular, KernelKind::Helmholtz, k_eddy, p1, p1, "Helmholtz HS P1xP1 (eddy)"},
        {OperatorKind::MaxwellEFIE, KernelKind::Helmholtz, k_eddy, rwg, rwg, "Maxwell EFIE RWG (eddy)"},
        {OperatorKind::MaxwellMFIE, KernelKind::Helmholtz, k_eddy, rwg, rwg, "Maxwell MFIE RWG (eddy)"},
        {OperatorKind::MaxwellEFIE, KernelKind::Helmholtz, k_wave, rwg, rwg, "Maxwell EFIE RWG (wave)"},
        {OperatorKind::VectorSingleLayer, KernelKind::Laplace, 0, rwg, rwg, "vector SL RWG"},
    };
    for (const Case& c : cases)
    {
        auto op = make_complex_operator({.op = c.op, .kernel = c.kernel, .k = c.k}, c.test, c.trial);
        CHECK(op->offloads());
        const double d = max_relative_difference(*op, sample_pairs(*c.test, *c.trial));
        std::printf("    %-28s max |GPU - CPU| / max |entry| = %.2e\n", c.name, d);
        CHECK(d < 1e-12);
    }
}

SLOW_TEST(gpu_hmatrix_matches_cpu)
{
    if (!gpu::enabled())
    {
        std::printf("    no GPU: skipped\n");
        return;
    }
    auto mesh = std::make_shared<Mesh>(gen::icosphere(0.05, 4)); // 5120 triangles
    auto rwg = make_space(mesh, SpaceKind::RWG);
    const cplx k = wavenumber_from_k2(cplx(0, -1.0 / (0.005 * 0.005) * 2));
    const OperatorSpec spec{.op = OperatorKind::MaxwellEFIE, .kernel = KernelKind::Helmholtz, .k = k};
    std::vector<cplx> x(rwg->ndofs), y_gpu(rwg->ndofs), y_cpu(rwg->ndofs);
    std::mt19937 rng(3);
    std::normal_distribution<double> nd;
    for (auto& v : x)
    {
        v = cplx(nd(rng), nd(rng));
    }
    HMatrix<cplx> H_gpu(make_complex_operator(spec, rwg, rwg), {.eps = 1e-6});
    H_gpu.apply(x.data(), y_gpu.data());
    gpu::set_enabled(false);
    HMatrix<cplx> H_cpu(make_complex_operator(spec, rwg, rwg), {.eps = 1e-6});
    gpu::set_enabled(true);
    H_cpu.apply(x.data(), y_cpu.data());
    double e = 0, n = 0;
    for (size_t i = 0; i < x.size(); ++i)
    {
        e += abs2(y_gpu[i] - y_cpu[i]), n += abs2(y_cpu[i]);
    }
    std::printf("    EFIE %d x %d: assembly GPU %.2fs, CPU %.2fs, matvec difference %.2e\n", H_gpu.rows(),
                H_gpu.cols(), H_gpu.stats().assembly_seconds, H_cpu.stats().assembly_seconds, std::sqrt(e / n));
    // ACA picks its pivots from the computed entries: round-off differences between CPU and
    // GPU lead to (equally good) different low-rank factors, so the two H-matrices agree to
    // about the ACA tolerance, not to round-off (the local matrices do, see above)
    CHECK(std::sqrt(e / n) < 1e-6);
}

// The fast multi-potential evaluation (ACA far field + exact near field) against the direct
// adaptive evaluation of every potential separately.
#include "test.hpp"

#include <mesh_bem/assembly/fast_potential.hpp>
#include <mesh_bem/mesh/generators.hpp>
#include <mesh_bem/mesh/topology.hpp>

#include <chrono>
#include <random>

using namespace mesh_tools::bem;

namespace
{
double seconds_since(std::chrono::steady_clock::time_point t0)
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}

// relative error of a against b, over all points and components
double relative_error(const std::vector<CVec3>& a, const std::vector<CVec3>& b)
{
    double e = 0, n = 0;
    for (size_t i = 0; i < a.size(); ++i)
    {
        for (int d = 0; d < 3; ++d)
        {
            e += abs2(a[i][d] - b[i][d]);
            n += abs2(b[i][d]);
        }
    }
    return std::sqrt(e / n);
}

void compare(KernelKind kernel, cplx k, double tolerance)
{
    auto mesh = std::make_shared<Mesh>(gen::icosphere(1.0, 3)); // 1280 triangles
    auto topo = std::make_shared<Topology>(build_topology(*mesh));
    auto rwg = make_space(mesh, SpaceKind::RWG, {}, topo);
    auto p0 = make_space(mesh, SpaceKind::P0, {}, topo);
    auto p1 = make_space(mesh, SpaceKind::P1, {}, topo);
    std::mt19937 rng(7);
    std::normal_distribution<double> nd;
    std::vector<cplx> a(rwg->ndofs), f(p0->ndofs), u(p1->ndofs);
    for (auto& v : u)
    {
        v = cplx(nd(rng), nd(rng));
    }
    for (auto& v : a)
    {
        v = cplx(nd(rng), nd(rng));
    }
    for (auto& v : f)
    {
        v = cplx(nd(rng), nd(rng));
    }
    // points on spheres from very close to the surface (inside and outside) to far away
    std::vector<Vec3> points;
    std::uniform_real_distribution<double> ud(-1, 1);
    for (double radius : {0.3, 0.9, 0.99, 0.999, 1.001, 1.01, 1.1, 1.5, 3.0, 10.0})
    {
        for (int i = 0; i < 400; ++i)
        {
            const Vec3 u = normalized(vec3(ud(rng), ud(rng), ud(rng)));
            points.push_back(radius * u);
        }
    }
    using K = FieldPotential;
    const std::vector<PotentialTerm> terms = {{K::VectorSingleLayer, rwg.get(), &a},
                                              {K::CurlVectorSingleLayer, rwg.get(), &a},
                                              {K::GradientSingleLayer, p0.get(), &f},
                                              {K::SingleLayer, p0.get(), &f},
                                              {K::DoubleLayer, p1.get(), &u}};
    auto t0 = std::chrono::steady_clock::now();
    const auto fast = evaluate_vector_potentials(kernel, k, terms, points);
    const double t_fast = seconds_since(t0);
    t0 = std::chrono::steady_clock::now();
    std::vector<std::vector<CVec3>> direct;
    for (const auto& term : terms)
    {
        if (term.kind == K::SingleLayer || term.kind == K::DoubleLayer)
        {
            PotentialSpec spec;
            spec.kind = term.kind == K::SingleLayer ? PotentialKind::SingleLayer : PotentialKind::DoubleLayer;
            spec.kernel = kernel;
            spec.k = k;
            spec.max_depth = 8;
            const auto values = evaluate_potential(spec, *term.space, *term.coeffs, points);
            std::vector<CVec3> as_vectors(points.size(), CVec3{});
            for (size_t i = 0; i < points.size(); ++i)
            {
                as_vectors[i][0] = values[i];
            }
            direct.push_back(as_vectors);
            continue;
        }
        const VectorPotentialKind kind = term.kind == K::VectorSingleLayer ? VectorPotentialKind::VectorSingleLayer
                                         : term.kind == K::CurlVectorSingleLayer
                                             ? VectorPotentialKind::CurlVectorSingleLayer
                                             : VectorPotentialKind::GradientSingleLayer;
        direct.push_back(evaluate_vector_potential(kind, kernel, k, *term.space, *term.coeffs, points));
    }
    const double t_direct = seconds_since(t0);
    std::printf("    %zu points: fast %.2fs, direct %.2fs\n", points.size(), t_fast, t_direct);
    for (size_t t = 0; t < terms.size(); ++t)
    {
        const double e = relative_error(fast[t], direct[t]);
        std::printf("    term %zu: relative difference %.2e\n", t, e);
        CHECK(e < tolerance);
    }
}
} // namespace

TEST(fast_potential_laplace)
{
    compare(KernelKind::Laplace, 0.0, 1e-5);
}

SLOW_TEST(fast_potential_eddy_helmholtz)
{
    // k^2 = -i w mu sigma with skin depth 0.2: strongly damped, as inside a conductor
    const double delta = 0.2;
    compare(KernelKind::Helmholtz, cplx(1.0, 1.0) / delta, 1e-5);
}

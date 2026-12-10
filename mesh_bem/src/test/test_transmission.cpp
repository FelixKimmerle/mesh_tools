#include "test.hpp"

#include <mesh_bem/kernel/bessel.hpp>
#include <mesh_bem/kernel/kernels.hpp>
#include <mesh_bem/mesh/generators.hpp>
#include <mesh_bem/solver/transmission.hpp>

using namespace mesh_tools::bem;

namespace
{
// relative L2 (nodal) error of the P1 trace against an analytic function
double trace_error(const TransmissionResult& r, const Mesh& m, const std::function<cplx(const Vec3&)>& exact)
{
    double e = 0, n = 0;
    for (int i = 0; i < r.p1->ndofs; ++i)
    {
        const cplx ex = exact(m.nodes[r.p1->parent_id[i]]);
        e += std::norm(r.u[i] - ex), n += std::norm(ex);
    }
    return std::sqrt(e / n);
}
} // namespace

// Sphere of permeability mu_r in a uniform field H0 e_z (scalar potential phi, H = -grad phi):
//   inside  phi = -3/(mu_r + 2) H0 z
TEST(transmission_permeable_sphere)
{
    const double mur = 10.0, H0 = 1.0;
    std::vector<TransmissionDomain> doms = {{.id = 0, .alpha = 1.0}, {.id = 1, .alpha = mur}};
    Excitation ex{0, [&](const Vec3& x) { return cplx(-H0 * x[2]); },
                  [&](const Vec3&) { return CVec3{{0.0, 0.0, -H0}}; }};
    double prev = 0;
    for (int level : {2, 3})
    {
        auto mesh = std::make_shared<Mesh>(gen::icosphere(1.0, level));
        const auto r = solve_transmission(mesh, doms, {ex});
        const double err = trace_error(r, *mesh, [&](const Vec3& x) { return cplx(-3 / (mur + 2) * H0 * x[2]); });
        // field at interior points
        const std::vector<Vec3> pts = {vec3(0.1, 0.2, 0.3), vec3(-0.3, 0.1, -0.5)};
        const auto in = evaluate_in_domain(r, mesh, doms, {ex}, 1, pts);
        const auto out = evaluate_in_domain(r, mesh, doms, {ex}, 0, {vec3(0, 0, 2.0)});
        const double out_exact = -H0 * 2.0 + H0 * (mur - 1) / (mur + 2) * 2.0 / 8.0;
        std::printf("    level %d (%d unknowns): trace error %.2e, inside %.5f (%.5f), outside %.5f (%.5f)\n", level,
                    r.unknowns, err, in[0].real(), -3 / (mur + 2) * 0.3, out[0].real(), out_exact);
        CHECK(err < (level == 2 ? 0.03 : 0.01));
        CHECK_NEAR(in[0].real(), -3 / (mur + 2) * H0 * 0.3, 0.01 * 0.3);
        CHECK_NEAR(out[0].real(), out_exact, 0.005 * std::abs(out_exact));
        if (prev)
        {
            CHECK(err < 0.5 * prev);
        }
        prev = err;
    }
}

// Dielectric cylinder (2D): inside phi = -2/(eps_r + 1) E0 x
TEST(transmission_dielectric_cylinder_2d)
{
    const double er = 4.0;
    std::vector<TransmissionDomain> doms = {{.id = 0, .alpha = 1.0}, {.id = 1, .alpha = er}};
    Excitation ex{0, [](const Vec3& x) { return cplx(-x[0]); }, [](const Vec3&) { return CVec3{{-1.0, 0.0, 0.0}}; }};
    auto mesh = std::make_shared<Mesh>(gen::circle(0.7, 128));
    const auto r = solve_transmission(mesh, doms, {ex});
    const double err = trace_error(r, *mesh, [&](const Vec3& x) { return cplx(-2 / (er + 1) * x[0]); });
    std::printf("    trace error %.2e\n", err);
    CHECK(err < 1e-3);
}

// Identical materials on both sides of every interface: the scattered field must vanish,
// u = u_inc everywhere (3D Helmholtz with complex k, quads + triangles, three domains).
SLOW_TEST(transmission_transparent_helmholtz3)
{
    const cplx k(2.0, 0.5);
    const Vec3 src = vec3(0.2, 3.0, 0.5);
    auto G = [&](const Vec3& x) {
        const double r = norm(x - src);
        return std::exp(cplx(0, 1) * k * r) / r;
    };
    auto dG = [&](const Vec3& x) {
        const Vec3 d = x - src;
        const double r = norm(d);
        const cplx f = std::exp(cplx(0, 1) * k * r) / r * (cplx(0, 1) * k - 1.0 / r) / r;
        return CVec3{{f * d[0], f * d[1], f * d[2]}};
    };
    std::vector<TransmissionDomain> doms = {
        {.id = 0, .alpha = 2.0, .k = k}, {.id = 1, .alpha = 2.0, .k = k}, {.id = 2, .alpha = 2.0, .k = k}};
    double prev = 0;
    for (int level : {0, 1})
    {
        auto mesh = std::make_shared<Mesh>(merge(gen::cubesphere(1.0, 4 << level, true, vec3(-1.5, 0, 0), 1, 0),
                                                 gen::icosphere(0.8, 1 + level, vec3(1.5, 0, 0), 2, 0)));
        for (bool hm : {false, true})
        {
            if (hm && level == 0)
            {
                continue;
            }
            SolverOptions opt;
            opt.hmatrix = hm;
            opt.hopt.eps = 1e-7;
            opt.gopt.tol = 1e-8;
            const auto r = solve_transmission(mesh, doms, {{0, G, dG}}, opt);
            const double err = trace_error(r, *mesh, G);
            std::printf("    level %d %s: %d unknowns, trace error %.2e, its %d, assembly %.2fs solve %.2fs\n", level,
                        hm ? "H-matrix" : "dense", r.unknowns, err, r.iterations, r.assembly_seconds, r.solve_seconds);
            if (hm)
            {
                CHECK(std::abs(err - prev) < 0.05 * prev); // same accuracy as dense
            }
            else if (prev)
            {
                CHECK(err < 0.4 * prev);
            }
            if (!hm)
            {
                prev = err;
            }
        }
    }
}

TEST(transmission_transparent_helmholtz2)
{
    const cplx k = wavenumber_from_k2(cplx(0, -30.0));
    const cplx gamma = cplx(0, -1) * k;
    const Vec3 src = vec3(1.5, 0.7, 0);
    auto u = [&](const Vec3& x) {
        cplx k0, k1;
        bessel_k01(gamma * norm(x - src), k0, k1);
        return k0;
    };
    auto du = [&](const Vec3& x) {
        cplx k0, k1;
        const Vec3 d = x - src;
        const double r = norm(d);
        bessel_k01(gamma * r, k0, k1);
        const cplx f = -gamma * k1 / r;
        return CVec3{{f * d[0], f * d[1], 0.0}};
    };
    std::vector<TransmissionDomain> doms = {{.id = 0, .k = k}, {.id = 1, .k = k}, {.id = 2, .k = k}};
    double prev = 0;
    for (int n : {48, 96, 192})
    {
        auto mesh = std::make_shared<Mesh>(gen::annulus(1.0, 0.5, n, n / 2));
        const auto r = solve_transmission(mesh, doms, {{0, u, du}});
        const double err = trace_error(r, *mesh, u);
        std::printf("    n %d: trace error %.2e\n", n, err);
        if (prev)
        {
            CHECK(err < 0.35 * prev);
        }
        prev = err;
    }
}

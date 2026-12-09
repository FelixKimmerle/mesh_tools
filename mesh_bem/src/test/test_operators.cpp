#include "test.hpp"

#include <mesh_bem/assembly/basis.hpp>
#include <mesh_bem/assembly/evaluator.hpp>
#include <mesh_bem/kernel/bessel.hpp>
#include <mesh_bem/kernel/kernels.hpp>
#include <mesh_bem/mesh/generators.hpp>
#include <mesh_bem/quadrature/rules.hpp>

using namespace mesh_tools::bem;

TEST(bessel_k01_vs_scipy)
{
    const double ref[][6] = {
        {0.1, 0.05, 2.3143029547026734, -0.4562403451086413, 7.847966253608484, -4.0472898177488785},
        {1.0, 1.0, 0.08019772694651779, -0.35727745928533017, 0.024568305523740397, -0.4597194738011893},
        {2.5, -0.3, 0.05827196309697271, 0.02162212140914261, 0.0684792919646588, 0.026773898322033314},
        {0.0, 1.5, -0.6007493646881809, -0.8039770267147642, -0.8764046172099561, -0.6476528767564671},
        {7.0, 7.0, 0.0001629277134631091, -0.0003210476844670182, 0.00015764950779380757, -0.000338115558450243},
        {1.99, 0.1, 0.11437106883630509, -0.014126625939333837, 0.140365150873905, -0.01857634643260766},
        {2.01, 0.0, 0.11250436099872803, 0.0, 0.13804087731920767, 0.0},
        {25.0, 25.0, 2.8237360059748455e-12, -7.436412767389162e-13, 2.844604524496999e-12, -7.790369120037723e-13},
        {0.001, 0.001, 6.677113597059148, -0.7853943248407971, 499.9960187452088, -500.00319585860956},
        {0.0, 4.0, 0.026610451105001945, 0.623841462521423, 0.10374061706870144, 0.6250602444803419}};
    for (const auto& r : ref)
    {
        cplx k0, k1;
        bessel_k01(cplx(r[0], r[1]), k0, k1);
        const double s0 = std::abs(cplx(r[2], r[3])), s1 = std::abs(cplx(r[4], r[5]));
        CHECK_NEAR(std::abs(k0 - cplx(r[2], r[3])) / s0, 0, 1e-12);
        CHECK_NEAR(std::abs(k1 - cplx(r[4], r[5])) / s1, 0, 1e-12);
    }
}

namespace
{
template <class T> std::vector<T> matvec(const Matrix<T>& A, const std::vector<T>& x)
{
    std::vector<T> y(A.rows);
    gemv(A, x.data(), y.data());
    return y;
}
template <class T> T dotv(const std::vector<T>& a, const std::vector<T>& b)
{
    T s{};
    for (size_t i = 0; i < a.size(); ++i)
    {
        s += a[i] * b[i];
    }
    return s;
}
// L2 projection rhs <f, phi_i> for scalar spaces (cheap: 6-point rule per cell)
template <class F> auto load_vector(const Space& s, F f)
{
    using T = decltype(f(Vec3{}, Vec3{}));
    std::vector<T> b(s.ndofs);
    const Mesh& m = *s.mesh;
    for (size_t k = 0; k < s.cells.size(); ++k)
    {
        const int c = s.cells[k];
        const int nv = m.nverts(c);
        // tensor / triangle rule through the generic mapper
        auto add = [&](auto tag) {
            using C = decltype(tag);
            const auto g = cell_geo<C>(m, c);
            const LocalBasis lb = local_basis(s, int(k));
            const quad::Rule2D* r;
            quad::Rule2D seg;
            if constexpr (C::type == CellType::Tri3)
            {
                r = &quad::triangle(8);
            }
            else if constexpr (C::type == CellType::Quad4)
            {
                r = &quad::square(5);
            }
            else
            {
                const auto& g1 = quad::gauss_legendre(6);
                for (size_t i = 0; i < g1.size(); ++i)
                {
                    seg.x.push_back(vec2(g1.x[i], 0)), seg.w.push_back(g1.w[i]);
                }
                r = &seg;
            }
            BasisAt ba;
            for (size_t q = 0; q < r->size(); ++q)
            {
                const PointGeo p = g.eval(r->x[q]);
                eval_basis<C>(lb, r->x[q], p, ba);
                const T v = f(p.x, p.n);
                for (int j = 0; j < lb.n; ++j)
                {
                    if (lb.dof[j] >= 0)
                    {
                        b[lb.dof[j]] += r->w[q] * p.J * ba.val[j] * v;
                    }
                }
            }
        };
        if (m.types[c] == CellType::Tri3)
        {
            add(Tri3{});
        }
        else if (m.types[c] == CellType::Quad4)
        {
            add(Quad4{});
        }
        else
        {
            add(Seg2{});
        }
        (void)nv;
    }
    return b;
}
} // namespace

// Spherical harmonic Y_1 = z on the unit sphere: V z = z/3, W z = 2/3 z, K z = -z/6.
TEST(laplace3_sphere_eigenvalues)
{
    for (bool quads : {false, true})
    {
        auto mesh = std::make_shared<Mesh>(quads ? gen::cubesphere(1.0, 8) : gen::icosphere(1.0, 3));
        auto p1 = make_space(mesh, SpaceKind::P1);
        std::vector<double> z(p1->ndofs);
        for (int i = 0; i < p1->ndofs; ++i)
        {
            z[i] = mesh->nodes[p1->parent_id[i]][2];
        }
        const auto Mt = mass_matrix(*p1, *p1);
        Matrix<double> M(p1->ndofs, p1->ndofs);
        for (size_t k = 0; k < Mt.v.size(); ++k)
        {
            M(Mt.r[k], Mt.c[k]) += Mt.v[k];
        }
        const double zz = dotv(z, matvec(M, z));
        const double V =
            dotv(z, matvec(make_real_operator({.op = OperatorKind::SingleLayer}, p1, p1)->dense(), z)) / zz;
        const double W =
            dotv(z, matvec(make_real_operator({.op = OperatorKind::Hypersingular}, p1, p1)->dense(), z)) / zz;
        const double K =
            dotv(z, matvec(make_real_operator({.op = OperatorKind::DoubleLayer}, p1, p1)->dense(), z)) / zz;
        const double Kp =
            dotv(z, matvec(make_real_operator({.op = OperatorKind::AdjointDoubleLayer}, p1, p1)->dense(), z)) / zz;
        std::printf("    %s: V %.6f (1/3)  W %.6f (2/3)  K %.6f  K' %.6f (-1/6)\n", quads ? "quads" : "tris", V, W, K,
                    Kp);
        CHECK_NEAR(V, 1.0 / 3, 0.01);
        CHECK_NEAR(W, 2.0 / 3, 0.02);
        CHECK_NEAR(K, -1.0 / 6, 0.01);
        CHECK_NEAR(Kp, -1.0 / 6, 0.01);
    }
}

// Interior Calderón identity  V dn u = (1/2 + K) u  for u = 1/|x - x0|, x0 outside,
// tested with P0 and u in P1: the error must converge (O(h^2) in this weak norm).
TEST(laplace3_calderon_convergence)
{
    const Vec3 x0 = vec3(1.5, 0.3, 0.2);
    auto u = [&](Vec3 x, Vec3) { return 1.0 / norm(x - x0); };
    auto dnu = [&](Vec3 x, Vec3 n) {
        const Vec3 d = x - x0;
        return -dot(d, n) / std::pow(norm(d), 3);
    };
    double prev = 0;
    for (int level = 1; level <= 3; ++level)
    {
        auto mesh = std::make_shared<Mesh>(gen::icosphere(1.0, level));
        auto p0 = make_space(mesh, SpaceKind::P0);
        auto p1 = make_space(mesh, SpaceKind::P1);
        // coefficients: P1 interpolation of u, P0 L2 projection of dn u
        std::vector<double> uh(p1->ndofs), qh = load_vector(*p0, dnu);
        for (int i = 0; i < p1->ndofs; ++i)
        {
            uh[i] = u(mesh->nodes[p1->parent_id[i]], {});
        }
        for (int c = 0; c < p0->ndofs; ++c)
        {
            qh[c] /= cell_measure(*mesh, p0->parent_id[c]);
        }
        const auto V = make_real_operator({.op = OperatorKind::SingleLayer}, p0, p0)->dense();
        const auto K = make_real_operator({.op = OperatorKind::DoubleLayer}, p0, p1)->dense();
        const auto Mt = mass_matrix(*p0, *p1);
        auto lhs = matvec(V, qh), Ku = matvec(K, uh);
        std::vector<double> res(p0->ndofs);
        for (int i = 0; i < p0->ndofs; ++i)
        {
            res[i] = lhs[i] - Ku[i];
        }
        for (size_t k = 0; k < Mt.v.size(); ++k)
        {
            res[Mt.r[k]] -= 0.5 * Mt.v[k] * uh[Mt.c[k]];
        }
        double err = 0, nrm = 0;
        for (int i = 0; i < p0->ndofs; ++i)
        {
            const double a = cell_measure(*mesh, p0->parent_id[i]);
            err += res[i] * res[i] / a, nrm += lhs[i] * lhs[i] / a;
        }
        err = std::sqrt(err / nrm);
        std::printf("    level %d: relative residual %.3e%s\n", level, err,
                    prev ? (" rate " + std::to_string(std::log2(prev / err))).c_str() : "");
        if (prev)
        {
            CHECK(err < 0.4 * prev);
        }
        prev = err;
    }
    CHECK(prev < 5e-3);
}

// The same with the Helmholtz kernel at a complex (eddy current like) wave number.
TEST(helmholtz3_calderon)
{
    const Vec3 x0 = vec3(1.4, 0.2, -0.3);
    const cplx k(2.0, 1.0);
    auto G = [&](Vec3 x, Vec3) {
        const double r = norm(x - x0);
        return std::exp(cplx(0, 1) * k * r) / r;
    };
    auto dG = [&](Vec3 x, Vec3 n) {
        const Vec3 d = x - x0;
        const double r = norm(d);
        return std::exp(cplx(0, 1) * k * r) / r * (cplx(0, 1) * k - 1.0 / r) * dot(d, n) / r;
    };
    double prev = 0;
    for (int level = 1; level <= 3; ++level)
    {
        auto mesh = std::make_shared<Mesh>(gen::icosphere(1.0, level));
        auto p0 = make_space(mesh, SpaceKind::P0);
        auto p1 = make_space(mesh, SpaceKind::P1);
        std::vector<cplx> uh(p1->ndofs), qh = load_vector(*p0, dG);
        for (int i = 0; i < p1->ndofs; ++i)
        {
            uh[i] = G(mesh->nodes[p1->parent_id[i]], {});
        }
        for (int c = 0; c < p0->ndofs; ++c)
        {
            qh[c] /= cell_measure(*mesh, p0->parent_id[c]);
        }
        const OperatorSpec sV{.op = OperatorKind::SingleLayer, .kernel = KernelKind::Helmholtz, .k = k};
        OperatorSpec sK = sV;
        sK.op = OperatorKind::DoubleLayer;
        const auto V = make_complex_operator(sV, p0, p0)->dense();
        const auto K = make_complex_operator(sK, p0, p1)->dense();
        const auto Mt = mass_matrix(*p0, *p1);
        auto lhs = matvec(V, qh), Ku = matvec(K, uh);
        std::vector<cplx> res(p0->ndofs);
        for (int i = 0; i < p0->ndofs; ++i)
        {
            res[i] = lhs[i] - Ku[i];
        }
        for (size_t kk = 0; kk < Mt.v.size(); ++kk)
        {
            res[Mt.r[kk]] -= 0.5 * Mt.v[kk] * uh[Mt.c[kk]];
        }
        double err = 0, nrm = 0;
        for (int i = 0; i < p0->ndofs; ++i)
        {
            const double a = cell_measure(*mesh, p0->parent_id[i]);
            err += std::norm(res[i]) / a, nrm += std::norm(lhs[i]) / a;
        }
        err = std::sqrt(err / nrm);
        std::printf("    level %d: relative residual %.3e\n", level, err);
        if (prev)
        {
            CHECK(err < 0.4 * prev);
        }
        prev = err;
    }
}

// 2D: unit circle, V 1 = -log(1) ... use radius 0.5: V 1 = -a log a (per unit density),
// and the Calderón identity for u = log|x - x0|.
TEST(laplace2_circle)
{
    const double a = 0.5;
    auto mesh = std::make_shared<Mesh>(gen::circle(a, 128));
    auto p0 = make_space(mesh, SpaceKind::P0);
    auto p1 = make_space(mesh, SpaceKind::P1);
    const auto V = make_real_operator({.op = OperatorKind::SingleLayer}, p0, p0)->dense();
    std::vector<double> one(p0->ndofs, 1.0);
    const double v11 = dotv(one, matvec(V, one));
    const double len = total_measure(*mesh);
    CHECK_NEAR(v11 / (len * len), -std::log(a) / (2 * pi) * 2 * pi * a / len, 1e-3);
    // K 1 = -1/2 (interior)
    const auto K = make_real_operator({.op = OperatorKind::DoubleLayer}, p0, p1)->dense();
    std::vector<double> one1(p1->ndofs, 1.0);
    CHECK_NEAR(dotv(one, matvec(K, one1)) / len, -0.5, 1e-6);
    // W: on u = x (Y_1): W x = x / (2a) for a circle of radius a
    const auto W = make_real_operator({.op = OperatorKind::Hypersingular}, p1, p1)->dense();
    std::vector<double> x(p1->ndofs);
    for (int i = 0; i < p1->ndofs; ++i)
    {
        x[i] = mesh->nodes[p1->parent_id[i]][0];
    }
    const auto Mt = mass_matrix(*p1, *p1);
    double xx = 0;
    for (size_t k = 0; k < Mt.v.size(); ++k)
    {
        xx += x[Mt.r[k]] * Mt.v[k] * x[Mt.c[k]];
    }
    CHECK_NEAR(dotv(x, matvec(W, x)) / xx, 1 / (2 * a), 2e-3);
}

// 2D Helmholtz (eddy current kernel): Calderón residual for u = K0(gamma |x - x0|).
TEST(helmholtz2_calderon)
{
    const cplx k = wavenumber_from_k2(cplx(0, -50.0)); // k^2 = -i omega mu sigma
    const cplx gamma = cplx(0, -1) * k;
    const Vec3 x0 = vec3(0.9, 0.4, 0);
    auto u = [&](Vec3 x, Vec3) {
        cplx k0, k1;
        bessel_k01(gamma * norm(x - x0), k0, k1);
        return k0;
    };
    auto dnu = [&](Vec3 x, Vec3 n) {
        cplx k0, k1;
        const Vec3 d = x - x0;
        bessel_k01(gamma * norm(d), k0, k1);
        return -gamma * k1 * dot(d, n) / norm(d);
    };
    double prev = 0;
    for (int n : {32, 64, 128})
    {
        auto mesh = std::make_shared<Mesh>(gen::circle(0.5, n));
        auto p0 = make_space(mesh, SpaceKind::P0);
        auto p1 = make_space(mesh, SpaceKind::P1);
        std::vector<cplx> uh(p1->ndofs), qh = load_vector(*p0, dnu);
        for (int i = 0; i < p1->ndofs; ++i)
        {
            uh[i] = u(mesh->nodes[p1->parent_id[i]], {});
        }
        for (int c = 0; c < p0->ndofs; ++c)
        {
            qh[c] /= cell_measure(*mesh, p0->parent_id[c]);
        }
        OperatorSpec s{.op = OperatorKind::SingleLayer, .kernel = KernelKind::Helmholtz, .k = k};
        const auto V = make_complex_operator(s, p0, p0)->dense();
        s.op = OperatorKind::DoubleLayer;
        const auto K = make_complex_operator(s, p0, p1)->dense();
        const auto Mt = mass_matrix(*p0, *p1);
        auto lhs = matvec(V, qh), Ku = matvec(K, uh);
        std::vector<cplx> res(p0->ndofs);
        for (int i = 0; i < p0->ndofs; ++i)
        {
            res[i] = lhs[i] - Ku[i];
        }
        for (size_t kk = 0; kk < Mt.v.size(); ++kk)
        {
            res[Mt.r[kk]] -= 0.5 * Mt.v[kk] * uh[Mt.c[kk]];
        }
        double err = 0, nrm = 0;
        for (int i = 0; i < p0->ndofs; ++i)
        {
            err += std::norm(res[i]), nrm += std::norm(lhs[i]);
        }
        err = std::sqrt(err / nrm);
        std::printf("    n=%d: relative residual %.3e\n", n, err);
        if (prev)
        {
            CHECK(err < 0.4 * prev);
        }
        prev = err;
    }
}

#include "test.hpp"

#include <mesh_bem/kernel/bessel.hpp>
#include <mesh_bem/mesh/generators.hpp>
#include <mesh_bem/solver/eddy2d.hpp>

using namespace mesh_tools::bem;

// Round wire, radius a, current I: internal impedance (e.g. Ramo, Whinnery, Van Duzer,
// "Fields and Waves", Sect. 5.17)  Z_i = gamma I0(gamma a) / (2 pi a sigma I1(gamma a)),
// gamma = sqrt(i omega mu sigma); plus the external part -i omega mu0/(2 pi) ln a of our
// gauge (A -> -mu0 I/(2 pi) ln r without additive constant).
TEST(eddy2d_round_wire_impedance)
{
    const double a = 0.01, sigma = 5.8e7, f = 1000.0;
    const double w = 2 * pi * f;
    const cplx gamma = std::sqrt(cplx(0, w * mu0 * sigma));
    cplx i0, i1;
    bessel_i01(gamma * a, i0, i1);
    const cplx Zi = gamma * i0 / (2 * pi * a * sigma * i1);
    const cplx Z = Zi - cplx(0, w) * mu0 / (2 * pi) * std::log(a);
    const double Rdc = 1 / (sigma * pi * a * a);
    std::printf("    a/delta = %.2f, R_ac/R_dc = %.4f\n", a * std::sqrt(w * mu0 * sigma / 2), Zi.real() / Rdc);
    double prev = 0;
    for (int n : {32, 64, 128})
    {
        auto mesh = std::make_shared<Mesh>(gen::circle(a, n));
        Eddy2DConfig cfg;
        cfg.frequency = f;
        cfg.conductors = {{.domain = 1, .sigma = sigma, .value = 1.0}};
        const auto r = solve_eddy2d(mesh, cfg);
        const auto& c = r.conductors[0];
        const double err = std::abs(c.impedance - Z) / std::abs(Z);
        const double errR = std::abs(c.impedance.real() - Z.real()) / Z.real();
        std::printf(
            "    n %3d: Z = %.6e %+.6ei (exact %.6e %+.6ei), rel err %.2e, R err %.2e, P %.6e (1/2 R I^2 %.6e)\n", n,
            c.impedance.real(), c.impedance.imag(), Z.real(), Z.imag(), err, errR, c.power, 0.5 * Z.real());
        CHECK_NEAR(c.current.real(), 1.0, 1e-10);
        CHECK_NEAR(c.power, 0.5 * c.impedance.real(), 1e-3 * c.power);
        if (prev)
        {
            CHECK(errR < 0.4 * prev);
        }
        prev = errR;
    }
    CHECK(prev < 2e-3);
    // receiver: flux per metre between two lines outside the wire, A = -mu0 I/(2 pi) ln r
    {
        auto mesh = std::make_shared<Mesh>(gen::circle(a, 128));
        Eddy2DConfig cfg;
        cfg.frequency = f;
        cfg.conductors = {{.domain = 1, .sigma = sigma, .value = 1.0}};
        const auto r = solve_eddy2d(mesh, cfg);
        const auto c = eddy2d_coil(r, mesh, cfg, vec3(0.02, 0, 0), vec3(0, -0.05, 0));
        const double exact = -mu0 / (2 * pi) * std::log(0.02 / 0.05);
        std::printf("    receiver flux %.6e (exact %.6e)\n", c.flux.real(), exact);
        CHECK(std::abs(c.flux - exact) < 1e-4 * exact);
    }
}

// Tube (conductor with a hole): inner radius b, outer a. In the hole A is constant, in the
// conductor A = c + C1 I0(gamma r) + C2 K0(gamma r) with dA/dr = 0 at r = b.
TEST(eddy2d_tube_impedance)
{
    const double a = 0.01, b = 0.007, sigma = 3.5e7, f = 2000.0, mur = 1.0;
    const double w = 2 * pi * f;
    const double mu = mu0 * mur;
    const cplx gamma = std::sqrt(cplx(0, w * mu * sigma));
    cplx i0a, i1a, i0b, i1b, k0a, k1a, k0b, k1b;
    bessel_i01(gamma * a, i0a, i1a);
    bessel_i01(gamma * b, i0b, i1b);
    bessel_k01(gamma * a, k0a, k1a);
    bessel_k01(gamma * b, k0b, k1b);
    // C1 I1(gb) = C2 K1(gb);  (1/mu) gamma (C1 I1(ga) - C2 K1(ga)) = -I/(2 pi a), I = 1
    const cplx ratio = i1b / k1b; // C2 = C1 * ratio
    const cplx C1 = -mu / (2 * pi * a * gamma * (i1a - ratio * k1a));
    const cplx C2 = C1 * ratio;
    const cplx c = -mu0 / (2 * pi) * std::log(a) - C1 * i0a - C2 * k0a;
    const cplx Z = cplx(0, w) * c;
    double prev = 0;
    for (int n : {48, 96, 192})
    {
        auto mesh = std::make_shared<Mesh>(gen::annulus(a, b, n, int(n * b / a)));
        Eddy2DConfig cfg;
        cfg.frequency = f;
        cfg.conductors = {{.domain = 1, .sigma = sigma, .mu_r = mur, .value = 1.0}};
        const auto r = solve_eddy2d(mesh, cfg);
        const double errR = std::abs(r.conductors[0].impedance.real() - Z.real()) / Z.real();
        const double err = std::abs(r.conductors[0].impedance - Z) / std::abs(Z);
        std::printf("    n %3d: R %.6e (exact %.6e), X %.6e (exact %.6e), R err %.2e, Z err %.2e\n", n,
                    r.conductors[0].impedance.real(), Z.real(), r.conductors[0].impedance.imag(), Z.imag(), errR, err);
        if (prev)
        {
            CHECK(errR < 0.4 * prev);
        }
        prev = errR;
    }
    CHECK(prev < 3e-3);
}

// Passive conducting cylinder in a uniform transverse field: the induced current must be
// zero (net) and the losses must match the analytic eddy current loss of a cylinder in a
// transverse field, P = pi a^2 * ... (here we only check symmetry and current balance) and
// that the field inside decays (shielding) when a >> delta.
TEST(eddy2d_cylinder_in_uniform_field)
{
    const double a = 0.01, sigma = 5.8e7, f = 5000.0;
    auto mesh = std::make_shared<Mesh>(gen::circle(a, 128));
    Eddy2DConfig cfg;
    cfg.frequency = f;
    cfg.uniform_B = vec3(0, 1e-3, 0);
    cfg.conductors = {{.domain = 1, .sigma = sigma, .value = 0.0}};
    const auto r = solve_eddy2d(mesh, cfg);
    CHECK(std::abs(r.conductors[0].current) < 1e-9);
    // analytic: A outside = -B0 x (1 + D a^2/r^2)... inside A = C I1(gamma r) cos(phi) form;
    // field at the center |B| relative to B0 for a/delta = a sqrt(w mu sigma/2)
    const double w = 2 * pi * f;
    const cplx gamma = std::sqrt(cplx(0, w * mu0 * sigma));
    cplx i0, i1;
    bessel_i01(gamma * a, i0, i1);
    // inside A = C I1(gamma r) cos(phi); outside A = -B0 r cos(phi) + D cos(phi)/r.
    // continuity of A and dA/dr at r = a (mu = mu0): C I1 = -B0 a + D/a,
    // C gamma I1' = -B0 - D/a^2, I1'(z) = I0(z) - I1(z)/z  ->  C = -2 B0 / (gamma I0(gamma a))
    const double B0 = 1e-3;
    const cplx C = -2 * B0 / (gamma * i0);
    // B at the center: A ~ C gamma r/2 cos(phi) => B_y = -dA/dx = -C gamma / 2
    const cplx By_center = -C * gamma / 2.0;
    const auto s = sample_eddy2d(r, mesh, cfg, {vec3(0, 0, 0), vec3(1e-4, 0, 0), vec3(0.005, 0, 0)});
    const cplx By_num = -(s.A[1] - s.A[0]) / 1e-4;
    std::printf("    B_y(center) = %.4e %+.4ei (exact %.4e %+.4ei)\n", By_num.real(), By_num.imag(), By_center.real(),
                By_center.imag());
    CHECK(std::abs(By_num - By_center) < 0.02 * std::abs(By_center));
    // the same from the B evaluation of sample_eddy2d
    CHECK(std::abs(s.By[0] - By_center) < 0.02 * std::abs(By_center));
    CHECK(std::abs(s.Bx[0]) < 1e-3 * std::abs(By_center));
    // A inside at r = a/2 on the x axis: C I1(gamma a/2)
    cplx i0h, i1h;
    bessel_i01(gamma * a / 2.0, i0h, i1h);
    const cplx Aexact = C * i1h;
    std::printf("    A(a/2, 0) = %.4e %+.4ei (exact %.4e %+.4ei)\n", s.A[2].real(), s.A[2].imag(), Aexact.real(),
                Aexact.imag());
    CHECK(std::abs(s.A[2] - Aexact) < 0.01 * std::abs(Aexact));
}

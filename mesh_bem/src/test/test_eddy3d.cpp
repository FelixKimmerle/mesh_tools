#include "test.hpp"

#include <mesh_bem/core/profile.hpp>
#include <mesh_bem/kernel/kernels.hpp>
#include <mesh_bem/mesh/generators.hpp>
#include <mesh_bem/quadrature/rules.hpp>
#include <mesh_bem/solver/eddy3d.hpp>

using namespace mesh_tools::bem;

TEST(loop_coil_field_vs_biot_savart)
{
    const Vec3 c = vec3(0.1, -0.2, 0.3), ax = normalized(vec3(0.3, 0.2, 1.0));
    const double R = 0.5;
    auto H = loop_coil_field(c, ax, R, 2.0);
    // polygon with many segments
    Vec3 e1 = normalized(cross(ax, vec3(1, 0, 0)));
    Vec3 e2 = cross(ax, e1);
    std::vector<Vec3> pts;
    const int n = 4000;
    for (int i = 0; i < n; ++i)
    {
        const double t = 2 * pi * i / n;
        pts.push_back(c + R * std::cos(t) * e1 + R * std::sin(t) * e2);
    }
    auto Hp = polygon_coil_field(pts, 2.0);
    for (Vec3 x : {vec3(0.3, 0.4, 0.9), vec3(0.1, -0.2, 0.3), vec3(-0.6, 0.1, 0.0), c + 0.3 * ax})
    {
        const CVec3 a = H(x), b = Hp(x);
        double err = 0, nrm = 0;
        for (int d = 0; d < 3; ++d)
        {
            err += std::norm(a[d] - b[d]), nrm += std::norm(b[d]);
        }
        CHECK(std::sqrt(err / nrm) < 1e-5);
    }
    // center: H = I / (2 R) along the axis
    const CVec3 h0 = H(c);
    CHECK_NEAR(std::abs(h0[0] * ax[0] + h0[1] * ax[1] + h0[2] * ax[2]), 2.0 / (2 * R), 1e-12);
}

// Conducting sphere in a uniform field (Landau & Lifshitz, ECM, Sect. 59): outside
// psi = -H0 z + D cos(theta)/r^2,  D = -(a^3/2) H0 [1 - 3/(k a)^2 + 3 cot(k a)/(k a)].
SLOW_TEST(eddy3d_sphere_uniform_field)
{
    const double a = 0.05, sigma = 1e6, f = 2000.0, H0 = 1.0;
    const double w = 2 * pi * f;
    const cplx k = wavenumber_from_k2(cplx(0, -w * mu0 * sigma));
    const cplx ka = k * a;
    const cplx Dex = -0.5 * a * a * a * H0 * (1.0 - 3.0 / (ka * ka) + 3.0 / (ka * std::tan(ka)));
    std::printf("    a/delta = %.2f, D exact = %.5e %+.5ei\n", a * std::sqrt(w * mu0 * sigma / 2), Dex.real(),
                Dex.imag());
    double prev = 0;
    for (int level : {1, 2, 3})
    {
        Eddy3DConfig cfg;
        cfg.frequency = f;
        cfg.conductors = {{.domain = 1, .sigma = sigma}};
        cfg.source = uniform_field(CVec3{{0.0, 0.0, H0}});
        const Mesh mesh = gen::icosphere(a, level);
        const auto r = solve_eddy3d(mesh, cfg);
        // D from the far field psi(0,0,z) = D / z^2
        const double z = 4 * a;
        const cplx Dfar = eddy3d_air_potential(r, {vec3(0, 0, z)})[0] * z * z;
        // analytic loss: P = (1/2) w mu0 Im(...) from the dipole: P = -2 pi w mu0 H0 Im(D)
        const double Pex = -2 * pi * w * mu0 * H0 * Dex.imag();
        const double err = std::abs(Dfar - Dex) / std::abs(Dex);
        std::printf("    level %d (%d unknowns): D = %.5e %+.5ei, rel err %.2e, P = %.5e (exact %.5e), %.1fs\n", level,
                    r.unknowns, Dfar.real(), Dfar.imag(), err, r.conductors[0].power, Pex,
                    r.assembly_seconds + r.solve_seconds);
        if (prev)
        {
            CHECK(err < 0.6 * prev);
        }
        prev = err;
        if (level == 3)
        {
            CHECK_NEAR(r.conductors[0].power, Pex, 0.03 * Pex);
        }
    }
    CHECK(prev < 0.02);
}

// Conducting sphere (radius a) next to a circular loop coil on the z axis. Outside, the
// potential of the coil is psi_ext = sum_l A_l r^l P_l(cos theta), the reaction of the sphere
// psi_r = sum_l B_l r^(-l-1) P_l with (mesh_bem/doc/manual (chapter "Eddy currents in 3D"))
//   B_l = -A_l a^(2l+1) l (l + 1 - g_l) / ((l + 1)(l + g_l)),  g_l = 1 + ka j_l'(ka)/j_l(ka).
// A_l follow from the Taylor series of the on-axis field H_z(z) = -d psi/dz.
SLOW_TEST(eddy3d_sphere_loop_coil)
{
    const double a = 0.05, sigma = 1e6, f = 2000.0;
    const double R = 1.5 * a, z0 = 2.0 * a;
    const double w = 2 * pi * f;
    const cplx k = wavenumber_from_k2(cplx(0, -w * mu0 * sigma));
    const cplx ka = k * a;
    // on-axis field of the coil, analytic in complex z: H_z = R^2 / (2 (R^2 + (z - z0)^2)^(3/2))
    auto Hz = [&](cplx z) { return R * R / (2.0 * std::pow(R * R + (z - z0) * (z - z0), 1.5)); };
    const int L = 40, M = 512;
    const double rho = 0.5 * std::sqrt(R * R + z0 * z0);
    std::vector<cplx> coef(L + 1, 0.0); // Taylor coefficients of H_z at 0
    for (int j = 0; j < M; ++j)
    {
        const double t = 2 * pi * j / M;
        const cplx zz = rho * std::exp(cplx(0, t));
        const cplx h = Hz(zz);
        for (int n = 0; n <= L; ++n)
        {
            coef[n] += h * std::exp(cplx(0, -n * t)) / double(M) / std::pow(rho, n);
        }
    }
    auto reaction = [&](double zt) {
        cplx psi = 0;
        for (int l = 1; l <= L; ++l)
        {
            const cplx Al = -coef[l - 1] / double(l); // H_z = -sum l A_l z^(l-1)
            // j_l / j_(l-1) by the continued fraction r_l = x / (2l + 1 - x r_(l+1))
            cplx rl = 0;
            for (int n = l + 60; n >= l; --n)
            {
                rl = ka / (2.0 * n + 1.0 - ka * rl);
            }
            const cplx g = ka / rl - double(l);
            const cplx Bl = -Al * std::pow(a, 2 * l + 1) * double(l) * (double(l) + 1.0 - g) /
                            ((double(l) + 1.0) * (double(l) + g));
            // on the axis: r = |z|, P_l(cos theta) = sign(z)^l
            psi += Bl * std::pow(std::abs(zt), -l - 1) * (zt < 0 && l % 2 ? -1.0 : 1.0);
        }
        return psi;
    };
    const double zt = -3 * a; // on the axis, on the far side of the sphere
    const cplx psi_exact = reaction(zt);
    double prev = 0;
    for (int level : {1, 2, 3})
    {
        Eddy3DConfig cfg;
        cfg.frequency = f;
        cfg.conductors = {{.domain = 1, .sigma = sigma}};
        cfg.source = loop_coil_field(vec3(0, 0, z0), vec3(0, 0, 1), R, 1.0);
        const auto r = solve_eddy3d(gen::icosphere(a, level), cfg);
        const cplx psi = eddy3d_air_potential(r, {vec3(0, 0, zt)})[0];
        const double err = std::abs(psi - psi_exact) / std::abs(psi_exact);
        std::printf("    level %d: psi_r = %.5e %+.5ei (series %.5e %+.5ei), rel err %.2e\n", level, psi.real(),
                    psi.imag(), psi_exact.real(), psi_exact.imag(), err);
        if (prev)
        {
            CHECK(err < 0.6 * prev);
        }
        prev = err;
    }
    CHECK(prev < 0.02);
}

// Thin conducting ring (torus, R >> r, r < skin depth) in an axial uniform field: the
// induced current follows the circuit law I = -i w mu0 H0 pi R^2 / (R_dc + i w L) with
// L = mu0 R (ln(8R/r) - 7/4) (uniform current; e.g. Grover, "Inductance Calculations").
// Without the cohomology unknown the solver would force I = 0.
SLOW_TEST(eddy3d_ring_in_axial_field)
{
    const double Rr = 0.1, rr = 0.01, sigma = 5.8e7, f = 10.0, H0 = 1.0;
    const double w = 2 * pi * f;
    const double Rdc = 2 * pi * Rr / (sigma * pi * rr * rr);
    const double L = mu0 * Rr * (std::log(8 * Rr / rr) - 1.75);
    const cplx Iex = cplx(0, -w * mu0 * H0 * pi * Rr * Rr) / cplx(Rdc, w * L);
    const double Pex = 0.5 * Rdc * std::norm(Iex);
    std::printf("    r/delta = %.2f, circuit model: |I| = %.4f A, arg %.4f, P = %.4e W\n",
                rr * std::sqrt(w * mu0 * sigma / 2), std::abs(Iex), std::arg(Iex), Pex);
    Eddy3DConfig cfg;
    cfg.frequency = f;
    cfg.conductors = {{.domain = 1, .sigma = sigma}};
    cfg.source = uniform_field(CVec3{{0.0, 0.0, H0}});
    cfg.source_potential = uniform_field_potential(CVec3{{0.0, 0.0, H0}});
    // the polygonal cross-section (nu/4 sides) has less area than the circle: R_dc is
    // higher by up to 5% on these meshes, so the error must shrink with refinement
    double prev = 1;
    for (int nu : {32, 48})
    {
        const Mesh mesh = gen::torus(Rr, rr, nu, nu / 4, true);
        const auto r = solve_eddy3d(mesh, cfg);
        CHECK(r.genus == 1);
        const cplx I = r.loop_currents.at(0);
        // the sign of I depends on the orientation of the meridian found by the topology
        const cplx Is = std::abs(I + Iex) < std::abs(I - Iex) ? -I : I;
        std::printf("    %d x %d: %d unknowns, I = %.4f %+.4fi (circuit %.4f %+.4fi), P = %.4e, %.1fs\n", nu, nu / 4,
                    r.unknowns, Is.real(), Is.imag(), Iex.real(), Iex.imag(), r.conductors[0].power,
                    r.assembly_seconds + r.solve_seconds);
        const double err = std::abs(Is - Iex) / std::abs(Iex);
        CHECK(err < 0.7 * prev);
        prev = err;
        CHECK_NEAR(r.conductors[0].power, Pex, 0.08 * Pex);
    }
    CHECK(prev < 0.06);
}

TEST(profile_report)
{
    profile::reset();
    Eddy3DConfig cfg;
    cfg.frequency = 1000;
    cfg.conductors = {{.domain = 1, .sigma = 1e6}};
    cfg.source = uniform_field(CVec3{{0.0, 0.0, 1.0}});
    solve_eddy3d(gen::icosphere(0.05, 1), cfg);
    const auto s = profile::sections();
    CHECK(!s.empty());
    std::printf("%s", profile::report().c_str());
    CHECK(profile::peak_rss_mb() > 0);
}

// Free space evaluation of a result: conducting sphere in a uniform field, outside a dipole
// psi_r = D cos(theta)/r^2, i.e. H_r = (3 (m.e_r) e_r - m) / (4 pi r^3) with m = 4 pi D e_z.
SLOW_TEST(eddy3d_field_evaluation_and_receiver_coil)
{
    const double a = 0.05, sigma = 1e6, f = 2000.0, H0 = 1.0;
    const double w = 2 * pi * f;
    const cplx k = wavenumber_from_k2(cplx(0, -w * mu0 * sigma));
    const cplx ka = k * a;
    const cplx D = -0.5 * a * a * a * H0 * (1.0 - 3.0 / (ka * ka) + 3.0 / (ka * std::tan(ka)));
    Eddy3DConfig cfg;
    cfg.frequency = f;
    cfg.conductors = {{.domain = 1, .sigma = sigma}};
    cfg.source = uniform_field(CVec3{{0.0, 0.0, H0}});
    cfg.source_potential = uniform_field_potential(CVec3{{0.0, 0.0, H0}});
    const auto r = solve_eddy3d(gen::icosphere(a, 3), cfg);

    // H outside
    const std::vector<Vec3> pts = {vec3(0, 0, 3 * a), vec3(0.04, -0.03, 0.06), vec3(-0.09, 0.02, -0.01)};
    const auto s = sample_eddy3d(r, cfg, pts);
    double worst = 0;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        const Vec3 x = pts[i];
        const double rr = norm(x);
        const Vec3 er = (1.0 / rr) * x;
        const cplx m = 4 * pi * D;
        CVec3 exact{};
        for (int d = 0; d < 3; ++d)
        {
            exact[d] = (d == 2 ? H0 : 0.0) + (3.0 * m * er[2] * er[d] - (d == 2 ? m : 0.0)) / (4 * pi * rr * rr * rr);
        }
        double e = 0, nrm = 0;
        for (int d = 0; d < 3; ++d)
        {
            e += std::norm(s.H[i][d] - exact[d]);
            nrm += std::norm(exact[d] - (d == 2 ? H0 : 0.0)); // relative to the reaction field
        }
        worst = std::max(worst, std::sqrt(e / nrm));
        CHECK(s.domain[i] == 0);
    }
    std::printf("    H outside: worst relative error of the reaction field %.2e\n", worst);
    CHECK(worst < 0.03);

    // B = curl A (finite differences)
    {
        const Vec3 x0 = vec3(0.03, 0.02, 0.07);
        const double h = 1e-4;
        std::vector<Vec3> p = {x0};
        for (int d = 0; d < 3; ++d)
        {
            Vec3 e{};
            e[d] = h;
            p.push_back(x0 + e);
            p.push_back(x0 - e);
        }
        const auto q = sample_eddy3d(r, cfg, p);
        auto dA = [&](int comp, int dir) { return (q.A[1 + 2 * dir][comp] - q.A[2 + 2 * dir][comp]) / (2 * h); };
        const CVec3 curlA{{dA(2, 1) - dA(1, 2), dA(0, 2) - dA(2, 0), dA(1, 0) - dA(0, 1)}};
        double e = 0, nrm = 0;
        for (int d = 0; d < 3; ++d)
        {
            e += std::norm(curlA[d] - q.B[0][d]);
            nrm += std::norm(q.B[0][d]);
        }
        std::printf("    |curl A - B| / |B| = %.2e\n", std::sqrt(e / nrm));
        CHECK(std::sqrt(e / nrm) < 1e-3);
    }

    // receiver coil coaxial above the sphere: dipole flux mu0 m R^2 / (2 (R^2 + z^2)^(3/2))
    {
        const double R = 2 * a, z = 3 * a;
        const auto sig = eddy3d_coil(r, cfg, circle_polygon(vec3(0, 0, z), vec3(0, 0, 1), R, 256));
        const cplx flux_r = mu0 * 4.0 * pi * D * R * R / (2.0 * std::pow(R * R + z * z, 1.5));
        // the polygon has slightly less area than the circle
        const double polygon_area = 0.5 * 256 * R * R * std::sin(2 * pi / 256);
        std::printf("    coil: source flux %.6e (exact %.6e), reaction flux %.5e %+.5ei (dipole %.5e %+.5ei)\n",
                    sig.flux_source.real(), mu0 * H0 * polygon_area, sig.flux_reaction.real(), sig.flux_reaction.imag(),
                    flux_r.real(), flux_r.imag());
        CHECK_NEAR(sig.flux_source.real(), mu0 * H0 * polygon_area, 1e-9 * mu0 * H0 * polygon_area);
        CHECK(std::abs(sig.flux_reaction - flux_r) < 0.03 * std::abs(flux_r));
        CHECK(std::abs(sig.emf - cplx(0, -w) * sig.flux) < 1e-12 * std::abs(sig.emf));
    }

    // inside: E = C j1(k r) sin(theta) e_phi (the TE dipole mode); continuity of H_r at r = a,
    // H_r = i/(omega mu) 2 C j1(k r) cos(theta) / r = (H0 + 2 D / a^3) cos(theta), fixes C
    {
        auto j1 = [](cplx z) { return std::sin(z) / (z * z) - std::cos(z) / z; };
        const cplx C = (H0 + 2.0 * D / (a * a * a)) * a * w * mu0 / (cplx(0, 2) * j1(k * a));
        const std::vector<Vec3> inside = {vec3(0.01, 0.0, 0.004), vec3(0.0, 0.03, 0.01), vec3(-0.04, 0.0, 0.0),
                                          vec3(0.02, 0.02, -0.03)};
        const auto q = sample_eddy3d(r, cfg, inside);
        double worst = 0;
        for (size_t i = 0; i < inside.size(); ++i)
        {
            const Vec3 x = inside[i];
            const double rr = norm(x), rho = std::hypot(x[0], x[1]);
            const double sin_theta = rho / rr;
            const Vec3 e_phi = vec3(-x[1] / rho, x[0] / rho, 0);
            const cplx E_phi = C * j1(k * rr) * sin_theta;
            double e = 0, nrm = 0;
            for (int d = 0; d < 3; ++d)
            {
                e += std::norm(q.E[i][d] - E_phi * e_phi[d]);
                nrm += std::norm(E_phi * e_phi[d]);
            }
            CHECK(q.domain[i] == 1);
            worst = std::max(worst, std::sqrt(e / nrm));
        }
        std::printf("    E inside: worst relative error %.2e\n", worst);
        CHECK(worst < 0.03);
    }
}

// Surface impedance boundary condition against the full conductor model and the analytic
// sphere: the SIBC neglects the curvature and the finite thickness of the skin layer, so its
// error must fall like delta / a; for delta ~ a it is meaningless.
SLOW_TEST(eddy3d_impedance_bc_vs_full)
{
    const double a = 0.05, sigma = 1e6, H0 = 1.0;
    const Mesh sphere = gen::icosphere(a, 3);
    std::printf("    %8s %9s | %11s %11s | %13s %13s | %8s %8s\n", "a/delta", "f [Hz]", "D err full", "D err SIBC",
                "SIBC vs full D", "SIBC vs full P", "t full", "t SIBC");
    double previous_model_error = 1e9;
    for (double a_over_delta : {1.0, 3.0, 10.0, 30.0})
    {
        const double delta = a / a_over_delta;
        const double f = 1.0 / (pi * mu0 * sigma * delta * delta); // delta = 1/sqrt(pi f mu sigma)
        const double w = 2 * pi * f;
        const cplx k = wavenumber_from_k2(cplx(0, -w * mu0 * sigma));
        const cplx ka = k * a;
        const cplx D = -0.5 * a * a * a * H0 * (1.0 - 3.0 / (ka * ka) + 3.0 / (ka * std::tan(ka)));
        cplx Dnum[2];
        double power[2], seconds[2];
        for (int sibc = 0; sibc < 2; ++sibc)
        {
            Eddy3DConfig cfg;
            cfg.frequency = f;
            cfg.conductors = {{.domain = 1, .sigma = sigma, .impedance_bc = bool(sibc)}};
            cfg.source = uniform_field(CVec3{{0.0, 0.0, H0}});
            const auto r = solve_eddy3d(sphere, cfg);
            const double z = 4 * a;
            Dnum[sibc] = eddy3d_air_potential(r, {vec3(0, 0, z)})[0] * z * z;
            power[sibc] = r.conductors[0].power;
            seconds[sibc] = r.assembly_seconds + r.solve_seconds;
        }
        // the SIBC model error, separated from the discretisation error (same mesh)
        const double model_D = std::abs(Dnum[1] - Dnum[0]) / std::abs(Dnum[0]);
        const double model_P = std::abs(power[1] - power[0]) / power[0];
        std::printf("    %8.1f %9.1f | %11.2e %11.2e | %13.2e %13.2e | %7.2fs %7.2fs\n", a_over_delta, f,
                    std::abs(Dnum[0] - D) / std::abs(D), std::abs(Dnum[1] - D) / std::abs(D), model_D, model_P,
                    seconds[0], seconds[1]);
        if (a_over_delta == 1.0)
        {
            CHECK(model_P > 0.3); // SIBC is not applicable when the skin depth is the size
        }
        if (a_over_delta >= 10.0)
        {
            CHECK(model_D < 0.02);
            CHECK(seconds[1] < 0.7 * seconds[0]);
        }
        CHECK(model_P < previous_model_error); // falls with the skin depth
        previous_model_error = model_P;
    }
}

// Impedance condition on a ring (cohomology path): at r/delta >> 1 the ring current tends to
// the inductive limit I = -Phi / L_ext, L_ext = mu0 R (ln(8R/r) - 2) (no internal inductance).
TEST(eddy3d_ring_impedance_bc_inductive_limit)
{
    const double Rr = 0.1, rr = 0.01, sigma = 5.8e7, H0 = 1.0;
    const double delta = rr / 10;
    const double f = 1.0 / (pi * mu0 * sigma * delta * delta);
    const double w = 2 * pi * f;
    const double L_ext = mu0 * Rr * (std::log(8 * Rr / rr) - 2.0);
    const double R_ac = 2 * pi * Rr / (sigma * 2 * pi * rr * delta); // current in a skin layer
    const cplx I_model = cplx(0, -w * mu0 * H0 * pi * Rr * Rr) / cplx(R_ac, w * L_ext);
    Eddy3DConfig cfg;
    cfg.frequency = f;
    cfg.conductors = {{.domain = 1, .sigma = sigma, .impedance_bc = true}};
    cfg.source = uniform_field(CVec3{{0.0, 0.0, H0}});
    cfg.source_potential = uniform_field_potential(CVec3{{0.0, 0.0, H0}});
    const auto r = solve_eddy3d(gen::torus(Rr, rr, 48, 12, true), cfg);
    const cplx I = r.loop_currents.at(0);
    const cplx Is = std::abs(I + I_model) < std::abs(I - I_model) ? -I : I;
    std::printf("    f = %.0f Hz: I = %.4f %+.4fi, thin ring model %.4f %+.4fi, %.2fs\n", f, Is.real(), Is.imag(),
                I_model.real(), I_model.imag(), r.assembly_seconds + r.solve_seconds);
    CHECK(std::abs(Is - I_model) < 0.06 * std::abs(I_model));
}

// Two separate conductors: psi has one free constant per surface, each must be fixed (a single
// stabilisation for all surfaces left the system singular, and the solution noisy). Two equal
// spheres placed symmetrically in a uniform field lose the same power, as each would alone
// up to their (weak) interaction.
TEST(eddy3d_two_separate_conductors)
{
    Eddy3DConfig cfg;
    cfg.frequency = 2000;
    cfg.conductors = {{.domain = 1, .sigma = 1e6}, {.domain = 2, .sigma = 1e6}};
    cfg.source_spec.uniform_H = CVec3{{0.0, 0.0, 1.0}};
    const Mesh a = gen::icosphere(0.05, 2, vec3(-0.2, 0, 0), 1, 0), b = gen::icosphere(0.05, 2, vec3(0.2, 0, 0), 2, 0);
    Mesh both = a;
    for (size_t c = 0; c < b.num_cells(); ++c)
    {
        auto cell = b.cells[c];
        for (auto& n : cell)
        {
            n += n >= 0 ? int(a.num_nodes()) : 0; // unused slots stay -1
        }
        both.add_cell(b.types[c], cell, b.dom_minus[c], b.dom_plus[c]);
    }
    both.nodes.insert(both.nodes.end(), b.nodes.begin(), b.nodes.end());
    const auto r = solve_eddy3d(both, cfg);
    Eddy3DConfig one = cfg;
    one.conductors = {{.domain = 1, .sigma = 1e6}};
    const auto r1 = solve_eddy3d(a, one);
    const double p0 = r.conductors[0].power, p1 = r.conductors[1].power, ps = r1.conductors[0].power;
    std::printf("    losses %.8e / %.8e W, alone %.8e W\n", p0, p1, ps);
    CHECK(std::abs(p0 - p1) < 1e-8 * p0);
    CHECK(std::abs(p0 - ps) < 1e-2 * ps);
}

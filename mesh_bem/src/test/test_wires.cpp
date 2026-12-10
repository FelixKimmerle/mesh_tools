// Thin wire sources: Biot–Savart field and vector potential of polygons, inductance matrix.
#include "test.hpp"

#include <mesh_bem/solver/eddy3d.hpp>

using namespace mesh_tools::bem;

namespace
{
double rel_err(const CVec3& a, const CVec3& b)
{
    double e = 0, n = 0;
    for (int d = 0; d < 3; ++d)
    {
        e += std::norm(a[d] - b[d]), n += std::norm(b[d]);
    }
    return std::sqrt(e / n);
}
} // namespace

TEST(wire_potential_vs_circular_loop)
{
    const Vec3 c = vec3(0.1, -0.2, 0.3), ax = normalized(vec3(0.3, 0.2, 1.0));
    const double R = 0.5;
    const auto pts = circle_polygon(c, ax, R, 4000);
    auto A = loop_coil_potential(c, ax, R, 2.0);
    auto Ap = polygon_coil_potential(pts, 2.0);
    auto Hp = polygon_coil_field(pts, 2.0);
    for (Vec3 x : {vec3(0.3, 0.4, 0.9), vec3(-0.6, 0.1, 0.0), c + 0.3 * ax + vec3(0.1, 0, 0)})
    {
        CHECK(rel_err(Ap(x), A(x)) < 1e-5);
        // curl A = H by central differences
        const double h = 1e-5;
        CVec3 curl{};
        for (int d = 0; d < 3; ++d)
        {
            const int d1 = (d + 1) % 3, d2 = (d + 2) % 3;
            Vec3 e1{}, e2{};
            e1[d1] = h, e2[d2] = h;
            curl[d] = (Ap(x + e1)[d2] - Ap(x - e1)[d2]) / (2 * h) - (Ap(x + e2)[d1] - Ap(x - e2)[d1]) / (2 * h);
        }
        CHECK(rel_err(curl, Hp(x)) < 1e-6);
    }
}

TEST(wire_inductance_circle_and_mutual)
{
    // self inductance of a thin circular loop (uniform current): mu0 R (ln(8 R / a) - 7/4)
    const double R = 0.1, a = 1e-3;
    WireSpec w;
    w.points = circle_polygon(vec3(0, 0, 0), vec3(0, 0, 1), R, 200);
    w.radius = a;
    // a second, coaxial loop: mutual inductance from the exact potential of the circle
    WireSpec w2 = w;
    w2.points = circle_polygon(vec3(0, 0, 0.05), vec3(0, 0, 1), 0.07, 200);
    const auto L = wire_inductance({w, w2});
    const double Lex = mu0 * R * (std::log(8 * R / a) - 1.75);
    std::printf("    L = %.5e H (circle formula %.5e), M = %.5e H\n", L[0][0], Lex, L[0][1]);
    CHECK_NEAR(L[0][0], Lex, 0.005 * Lex);
    const auto A1 = loop_coil_potential(vec3(0, 0, 0), vec3(0, 0, 1), R, 1.0);
    cplx M = 0;
    const auto& p = w2.points;
    for (size_t i = 0; i < p.size(); ++i)
    {
        const Vec3 x = 0.5 * (p[i] + p[(i + 1) % p.size()]), dl = p[(i + 1) % p.size()] - p[i];
        const CVec3 Ax = A1(x);
        M += mu0 * (Ax[0] * dl[0] + Ax[1] * dl[1] + Ax[2] * dl[2]);
    }
    CHECK_NEAR(L[0][1], M.real(), 2e-3 * M.real());
    CHECK(L[0][1] == L[1][0]);
}

#include <mesh_bem/mesh/generators.hpp>

namespace
{
// a copper ring (torus around z) and its thin-ring circuit model at low frequency
struct Ring
{
    double R = 0.1, r = 0.01, sigma = 5.8e7, f = 10.0;
    double Rdc() const
    {
        return 2 * pi * R / (sigma * pi * r * r);
    }
    double L() const
    {
        return mu0 * R * (std::log(8 * R / r) - 1.75);
    }
    Mesh mesh() const
    {
        return gen::torus(R, r, 48, 12, true);
    }
};
} // namespace

// the sign convention of the loop currents: positive = counter-clockwise about loop_axes[a]
SLOW_TEST(eddy3d_loop_current_orientation)
{
    const Ring ring;
    const double w = 2 * pi * ring.f, H0 = 1.0;
    // EMF counter-clockwise about +z: -i w mu0 H0 pi R^2
    const cplx Iex = cplx(0, -w * mu0 * H0 * pi * ring.R * ring.R) / cplx(ring.Rdc(), w * ring.L());
    Eddy3DConfig cfg;
    cfg.frequency = ring.f;
    cfg.conductors = {{.domain = 1, .sigma = ring.sigma}};
    cfg.source_spec.uniform_H = CVec3{{0.0, 0.0, H0}};
    const auto r = solve_eddy3d(ring.mesh(), cfg);
    const cplx Iz = r.loop_currents.at(0) * dot(r.loop_axes.at(0), vec3(0, 0, 1));
    std::printf("    I about +z = %.4f %+.4fi (circuit %.4f %+.4fi)\n", Iz.real(), Iz.imag(), Iex.real(), Iex.imag());
    CHECK(std::abs(Iz - Iex) < 0.1 * std::abs(Iex));
    std::printf("    loop axis (%.4f, %.4f, %.4f)\n", r.loop_axes[0][0], r.loop_axes[0][1], r.loop_axes[0][2]);
    CHECK(std::abs(r.loop_axes[0][2]) > 0.99);
}

// a driven ring: prescribed current, no other source. Its center field is about I / (2 R),
// and the losses about 1/2 R_dc I^2 (low frequency: uniform current).
SLOW_TEST(eddy3d_driven_ring)
{
    const Ring ring;
    Eddy3DConfig cfg;
    cfg.frequency = ring.f;
    cfg.conductors = {{.domain = 1, .sigma = ring.sigma, .driven = true, .current = 2.0, .axis = vec3(0, 0, -1)}};
    const auto r = solve_eddy3d(ring.mesh(), cfg);
    const double s = dot(r.loop_axes.at(0), vec3(0, 0, -1)) > 0 ? 1.0 : -1.0;
    CHECK(std::abs(s * r.loop_currents.at(0) - 2.0) < 1e-10);
    const auto f = sample_eddy3d(r, cfg, {vec3(0, 0, 0)});
    std::printf("    H_z(0) = %.4f %+.4fi (thin ring %.4f), P = %.4e W (1/2 R_dc I^2 %.4e)\n", f.H[0][2].real(),
                f.H[0][2].imag(), -2.0 / (2 * ring.R), r.conductors[0].power, 0.5 * ring.Rdc() * 4.0);
    CHECK_NEAR(f.H[0][2].real(), -2.0 / (2 * ring.R), 0.02 * 2.0 / (2 * ring.R));
    CHECK_NEAR(r.conductors[0].power, 0.5 * ring.Rdc() * 4.0, 0.08 * 0.5 * ring.Rdc() * 4.0);
}

// a coil (wire loop) coaxial with the ring: current drive and voltage drive give the same
// solution, and its impedance matches the transformer model Z = R_w + i w L_w + w^2 M^2 / Z_ring
SLOW_TEST(eddy3d_wire_coil_current_and_voltage)
{
    const Ring ring;
    const double w = 2 * pi * ring.f;
    WireSpec coil;
    coil.points = circle_polygon(vec3(0, 0, 0.03), vec3(0, 0, 1), 0.08, 96);
    coil.radius = 1e-3;
    coil.resistance = 0.01;
    coil.current = 1.0;
    Eddy3DConfig cfg;
    cfg.frequency = ring.f;
    cfg.conductors = {{.domain = 1, .sigma = ring.sigma}};
    cfg.source_spec.wires = {coil};
    const Mesh mesh = ring.mesh();
    const auto r1 = solve_eddy3d(mesh, cfg);
    const cplx V1 = r1.wires.at(0).voltage;
    // transformer model (thin ring at its centre line)
    WireSpec centre;
    centre.points = circle_polygon(vec3(0, 0, 0), vec3(0, 0, 1), ring.R, 96);
    centre.radius = ring.r;
    const auto L = wire_inductance({coil, centre});
    const cplx Zmodel = coil.resistance + cplx(0, w * L[0][0]) + w * w * L[0][1] * L[0][1] / cplx(ring.Rdc(), w * ring.L());
    std::printf("    current drive: V = %.5e %+.5ei, model %.5e %+.5ei\n", V1.real(), V1.imag(), Zmodel.real(),
                Zmodel.imag());
    // reflected part (what the ring adds): within the accuracy of the ring model
    const cplx Zring = V1 - coil.resistance - cplx(0, w * L[0][0]);
    const cplx Zring_model = Zmodel - coil.resistance - cplx(0, w * L[0][0]);
    CHECK(std::abs(Zring - Zring_model) < 0.1 * std::abs(Zring_model));
    // voltage drive with that voltage: current 1, the same ring current
    cfg.source_spec.wires[0].voltage_driven = true;
    cfg.source_spec.wires[0].voltage = V1;
    cfg.source_spec.wires[0].current = 0.0;
    const auto r2 = solve_eddy3d(mesh, cfg);
    std::printf("    voltage drive: I = %.8f %+.8fi, ring %.5e / %.5e\n", r2.wires[0].current.real(),
                r2.wires[0].current.imag(), std::abs(r2.loop_currents[0]), std::abs(r1.loop_currents[0]));
    CHECK(std::abs(r2.wires[0].current - 1.0) < 1e-6);
    CHECK(std::abs(r2.loop_currents[0] - r1.loop_currents[0]) < 1e-6 * std::abs(r1.loop_currents[0]));
    CHECK(std::abs(r2.conductors[0].power - r1.conductors[0].power) < 1e-6 * r1.conductors[0].power);
}

// The E-phi driver (E-based BEM-BEM coupling): convergence to the exact sphere solution and
// agreement with the H-psi driver, also for a conductor with a hole, where E-phi needs no
// inside / outside classification of the cohomology loops.
#include "test.hpp"

#include <mesh_bem/drivers/eddy3d_ephi.hpp>
#include <mesh_bem/drivers/eddy3d_hpsi.hpp>
#include <mesh_bem/kernel/kernels.hpp>
#include <mesh_bem/mesh/generators.hpp>
#include <mesh_bem/reference/analytic.hpp>

using namespace mesh_tools::bem;

TEST(eddy3d_ephi_sphere_uniform_field)
{
    const double a = 0.05, sigma = 1e6, f = 2000.0;
    const auto exact = reference::sphere_in_uniform_field(a, sigma, 1.0, 2 * pi * f, 1.0);
    EddyScene scene;
    scene.frequency = f;
    scene.conductors = {{.domain = 1, .sigma = sigma}};
    scene.source = uniform_field(CVec3{{0.0, 0.0, 1.0}});
    scene.source_potential = uniform_field_potential(CVec3{{0.0, 0.0, 1.0}});
    const std::vector<Vec3> z = {vec3(0, 0, 4 * a)};
    const cplx Hx = exact.H_reaction(z)[0][2];
    double prev = 1;
    for (int level : {1, 2})
    {
        const Mesh mesh = gen::icosphere(a, level);
        const auto e = eddy3d_ephi(mesh, scene);
        const auto h = eddy3d_hpsi(mesh, scene);
        const cplx He = sample_fields(e, scene, z, FieldPart::Reaction).H[0][2];
        const cplx Hh = sample_fields(h, scene, z, FieldPart::Reaction).H[0][2];
        const double err = std::abs(He - Hx) / std::abs(Hx);
        std::printf("    level %d: E-phi error %.2e, |E-phi - H-psi| %.2e, P %.5e (H-psi %.5e, exact %.5e)\n", level,
                    err, std::abs(He - Hh) / std::abs(Hx), e.conductors[0].power, h.conductors[0].power,
                    exact.losses());
        CHECK(err < 0.3 * prev);
        CHECK(std::abs(He - Hh) < 0.1 * std::abs(He - Hx)); // the formulations agree better than with the exact
        prev = err;
    }
    CHECK(prev < 0.05);
}

SLOW_TEST(eddy3d_ephi_ring_matches_hpsi)
{
    // genus 1: E-phi takes both cohomology loops as unknowns, H-psi needs the classification
    EddyScene scene;
    scene.frequency = 10.0;
    scene.conductors = {{.domain = 1, .sigma = 5.8e7}};
    scene.source = uniform_field(CVec3{{0.0, 0.0, 1.0}});
    scene.source_potential = uniform_field_potential(CVec3{{0.0, 0.0, 1.0}});
    const Mesh ring = gen::torus(0.1, 0.01, 48, 12, true);
    const auto e = eddy3d_ephi(ring, scene);
    const auto h = eddy3d_hpsi(ring, scene);
    const std::vector<Vec3> pts = {vec3(0, 0, 0), vec3(0, 0, 0.05)};
    const auto Be = sample_fields(e, scene, pts).B, Bh = sample_fields(h, scene, pts).B;
    double diff = 0, ref = 0;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        for (int d = 0; d < 3; ++d)
        {
            diff += std::norm(Be[i][d] - Bh[i][d]);
            ref += std::norm(Bh[i][d]);
        }
    }
    std::printf("    ring: |B_E-phi - B_H-psi| / |B| = %.2e, P %.4e vs %.4e\n", std::sqrt(diff / ref),
                e.conductors[0].power, h.conductors[0].power);
    CHECK(std::sqrt(diff / ref) < 5e-3);
    CHECK_NEAR(e.conductors[0].power, h.conductors[0].power, 0.02 * h.conductors[0].power);
}

TEST(eddy3d_ephi_impedance_condition_matches_hpsi)
{
    // the surface impedance condition (a / delta ~ 54): the same model as H-psi's, so the formulations
    // agree to the discretisation error, while the full model differs by the model error
    EddyScene scene;
    scene.frequency = 5000.0;
    scene.conductors = {{.domain = 1, .sigma = 5.8e7, .impedance_bc = true}};
    scene.source = uniform_field(CVec3{{0.0, 0.0, 1.0}});
    scene.source_potential = uniform_field_potential(CVec3{{0.0, 0.0, 1.0}});
    EddyScene full = scene;
    full.conductors[0].impedance_bc = false;
    const Mesh mesh = gen::icosphere(0.05, 3);
    const double e = eddy3d_ephi(mesh, scene).conductors[0].power;
    const double h = eddy3d_hpsi(mesh, scene).conductors[0].power;
    const double f = eddy3d_ephi(mesh, full).conductors[0].power;
    std::printf("    losses: E-phi IBC %.6e, H-psi IBC %.6e, E-phi full %.6e\n", e, h, f);
    CHECK(std::abs(e - h) < 2e-5 * h);
    CHECK(std::abs(e - f) > 1e-4 * f && std::abs(e - f) < 1e-2 * f);
}

// Example 3 (intermediate): a magnetic sphere in a uniform field - transmission problem
// ======================================================================================
//
// Physics
//   A sphere of relative permeability mu_r in a uniform field H0 concentrates the field
//   lines (magnetic shielding, flux concentrators, magnetic particles, MRI susceptibility
//   artefacts). Mathematically identical: a dielectric sphere in a uniform electric field
//   (eps_r instead of mu_r), heat conduction around an inclusion, effective media
//   (Clausius–Mossotti / Maxwell Garnett).
//
// PDE (two domains, magnetic scalar potential phi, H = -grad phi)
//   -div(mu grad phi) = 0 in both domains, phi and mu dphi/dn continuous at the surface,
//   phi -> -H0 z at infinity.  Exact solution inside: H = 3/(mu_r + 2) H0.
//
// Formulation: the single-trace formulation (drivers/transmission_stf.hpp). Unknowns are the
//   potential (P1) and the flux mu dphi/dn (P0) on the interface; each domain contributes
//   its Calderón identity, the identity terms cancel when they are added.
#include <mesh_bem/mesh/generators.hpp>
#include <mesh_bem/drivers/transmission_stf.hpp>

#include <cstdio>

using namespace mesh_tools::bem;

int main()
{
    const double mu_r = 50.0, H0 = 1.0;
    const std::vector<TransmissionDomain> domains = {{.id = 0, .alpha = 1.0}, {.id = 1, .alpha = mu_r}};
    const Excitation uniform_field{0, [&](const Vec3& x) { return cplx(-H0 * x[2]); },
                                   [&](const Vec3&) { return CVec3{{0.0, 0.0, -H0}}; }};
    const double H_inside_exact = 3.0 / (mu_r + 2.0) * H0;
    std::printf("mu_r = %.0f, exact H inside = %.6f H0 (shielding factor %.1f)\n", mu_r, H_inside_exact,
                1.0 / H_inside_exact);
    for (int level = 1; level <= 3; ++level)
    {
        auto mesh = std::make_shared<Mesh>(gen::icosphere(1.0, level));
        const TransmissionResult result = transmission_stf(mesh, domains, {uniform_field});
        // H_z inside from a central difference of phi at two interior points
        const double h = 0.05;
        const auto phi = evaluate_in_domain(result, mesh, domains, {uniform_field}, 1, {vec3(0, 0, -h), vec3(0, 0, h)});
        const double Hz = -(phi[1].real() - phi[0].real()) / (2 * h);
        std::printf("  %4d unknowns: H_inside = %.6f H0, error %.2e\n", result.unknowns, Hz,
                    std::abs(Hz - H_inside_exact) / H_inside_exact);
    }
    return 0;
}

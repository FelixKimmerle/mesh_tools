// Example 7 (advanced): induction heating of a sphere by a coil - 3D eddy currents
// =================================================================================
//
// Physics
//   A coil with alternating current induces eddy currents in a nearby conductor, which
//   heat it (induction hobs, hardening, melting, levitation melting), damp it (eddy current
//   brakes) or reveal defects (eddy current testing). The power absorbed depends on the
//   ratio of size to skin depth: at low frequency it grows like omega^2, at high frequency
//   like sqrt(omega).
//
// PDE (frequency domain, eddy current approximation: displacement currents neglected)
//   conductor:  curl curl E + i omega mu sigma E = 0,   H = i/(omega mu) curl E
//   air:        H = H_coil - grad psi,  Laplace psi = 0
//   surface:    n x H and mu H.n continuous
//
// Formulation (solver/eddy3d.hpp): the Maxwell–Calderón identity of the conductor (RWG
//   functions for e = n x E) coupled to the Laplace identity of the air (P1 for psi). The
//   coil acts through its exact field (elliptic integrals) on the surface.
//
// Reference: the multipole solution for a conducting sphere (mesh_bem/doc/manual, eddy currents;
//   tested in mesh_bem/src/test/test_eddy3d.cpp). Here we print the losses over frequency.
#include <mesh_bem/core/profile.hpp>
#include <mesh_bem/io/vtu.hpp>
#include <mesh_bem/mesh/generators.hpp>
#include <mesh_bem/drivers/eddy3d_hpsi.hpp>

#include <cstdio>

using namespace mesh_tools::bem;

int main()
{
    const double radius = 0.02, sigma = 1e7; // a 4 cm steel-like (but non-magnetic) ball
    const double coil_radius = 0.03, coil_height = 0.03, coil_current = 100.0;
    const Mesh sphere = gen::icosphere(radius, 3);
    std::printf("sphere r = %g mm, coil r = %g mm at z = %g mm, I = %g A\n", radius * 1e3, coil_radius * 1e3,
                coil_height * 1e3, coil_current);
    std::printf("%10s %10s %14s\n", "f [Hz]", "r/delta", "losses [W]");
    for (double f : {50.0, 200.0, 1e3, 5e3, 2e4})
    {
        EddyScene config;
        config.frequency = f;
        config.conductors = {{.domain = 1, .sigma = sigma}};
        config.source = loop_coil_field(vec3(0, 0, coil_height), vec3(0, 0, 1), coil_radius, coil_current);
        config.source_potential =
            loop_coil_potential(vec3(0, 0, coil_height), vec3(0, 0, 1), coil_radius, coil_current);
        const EddySolution result = eddy3d_hpsi(sphere, config);
        const double omega = 2 * pi * f;
        std::printf("%10.0f %10.2f %14.5e\n", f, radius * std::sqrt(omega * mu0 * sigma / 2),
                    result.conductors[0].power);
        if (f == 5e3)
        {
            write_mesh("induction_sphere.vtu", *result.surface, result.fields);
        }
    }
    std::printf("\nwrote induction_sphere.vtu (color by J_surface_density_abs)\n%s", profile::report().c_str());
    return 0;
}

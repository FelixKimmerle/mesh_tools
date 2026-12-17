// Example 8 (expert): the Thomson jumping ring - eddy currents in a conductor with a hole
// ========================================================================================
//
// Physics
//   An aluminium ring around the axis of an AC coil is thrown upwards (Elihu Thomson,
//   1887): the coil's flux through the ring's hole induces a current around the ring
//   (Faraday), which is repelled by the coil (Lenz). The same physics: shorted turns in
//   transformers, induction rings for heating, eddy current losses in metal enclosures
//   with openings, superconducting flux trapping.
//
// Why it is hard for BEM
//   The air around a ring is not simply connected: a loop through the hole cannot be
//   shrunk to a point without crossing the conductor. A scalar potential psi (H = -grad
//   psi) is then multivalued: its jump around the ring is the net ring current I. mesh_bem
//   finds the loops of the surface (tree–cotree), decides with linking numbers which one
//   bounds inside the ring (current loop) and which one outside (around the hole), adds
//   one unknown I per hole with a closed, non-exact edge field (cohomology), and closes the
//   system with Faraday's law along the outside loop:
//       oint E . dl = -i omega (flux of B through the hole),
//   the flux being a line integral of the vector potential (mesh_bem/doc/manual, cohomology).
//
// Check: a thin ring behaves like an RL circuit, I = -i omega Phi_coil / (R + i omega L).
#include <mesh_bem/io/vtu.hpp>
#include <mesh_bem/mesh/generators.hpp>
#include <mesh_bem/drivers/eddy3d_hpsi.hpp>

#include <cstdio>

using namespace mesh_tools::bem;

int main()
{
    const double ring_radius = 0.03, wire_radius = 0.004, sigma = 3.5e7; // aluminium
    const double coil_radius = 0.025, coil_current = 1.0;
    const double ring_height = 0.0; // ring in the plane z = 0, coil 1 cm below
    const Vec3 coil_center = vec3(0, 0, -0.01);
    const Mesh ring = gen::torus(ring_radius, wire_radius, 48, 12, true, vec3(0, 0, ring_height));
    // flux of the coil through the ring (A_phi line integral along the ring centre line)
    const FieldFn coil_A = loop_coil_potential(coil_center, vec3(0, 0, 1), coil_radius, coil_current);
    const CVec3 A_on_ring = coil_A(vec3(ring_radius, 0, ring_height));
    const cplx flux = mu0 * A_on_ring[1] * 2.0 * pi * ring_radius;
    const double R = 2 * pi * ring_radius / (sigma * pi * wire_radius * wire_radius);
    const double L = mu0 * ring_radius * (std::log(8 * ring_radius / wire_radius) - 1.75);
    std::printf("ring R = %g mm, wire r = %g mm; circuit model R = %.3e Ohm, L = %.3e H, flux/I_coil = %.3e Wb/A\n",
                ring_radius * 1e3, wire_radius * 1e3, R, L, std::abs(flux));
    std::printf("%10s %14s %14s %14s\n", "f [Hz]", "|I_ring| BEM", "|I_ring| RL", "losses [W]");
    for (double f : {5.0, 20.0, 50.0, 200.0})
    {
        EddyScene config;
        config.frequency = f;
        config.conductors = {{.domain = 1, .sigma = sigma, .name = "ring"}};
        config.source = loop_coil_field(coil_center, vec3(0, 0, 1), coil_radius, coil_current);
        config.source_potential = coil_A;
        const EddySolution result = eddy3d_hpsi(ring, config);
        const double omega = 2 * pi * f;
        const cplx I_circuit = cplx(0, -omega) * flux / cplx(R, omega * L);
        std::printf("%10.0f %14.5f %14.5f %14.5e\n", f, std::abs(result.loop_currents.at(0)), std::abs(I_circuit),
                    result.conductors[0].power);
        if (f == 50.0)
        {
            write_mesh("jumping_ring.vtu", *result.surface, result.fields);
        }
    }
    std::printf("(at higher frequency the skin effect and the thin-ring model diverge)\n");
    return 0;
}

// Example 5 (intermediate): skin effect in a round wire - 2D eddy currents
// =========================================================================
//
// Physics
//   An alternating current crowds towards the surface of a conductor: the current density
//   decays over the skin depth delta = sqrt(2 / (omega mu sigma)). The resistance rises
//   (AC losses in cables, windings, PCB traces, induction heating) and the internal
//   inductance falls. Known since Kelvin (1887) and Heaviside.
//
// PDE (currents along z, vector potential A = A_z(x, y), time factor exp(i omega t))
//   conductor:  -1/mu Laplace A + i omega sigma A = sigma V    (V: voltage per metre)
//   air:        Laplace A = 0
//   interface:  A and 1/mu dA/dn continuous;  total current I = int sigma (V - i omega A)
//
// Formulation
//   Only the circle is meshed. Inside, u = A - V/(i omega) solves the modified Helmholtz
//   equation (k^2 = -i omega mu sigma, kernel K0(sqrt(i omega mu sigma) r) / 2 pi); outside
//   the Laplace kernel -log(r) / 2 pi. The single-trace formulation couples both; V is an
//   extra unknown fixed by the prescribed current (solver/eddy2d.hpp).
//
// Reference (internal impedance per metre):  Z_i = gamma I0(gamma a) / (2 pi a sigma I1(gamma a)),
//   gamma = sqrt(i omega mu sigma) (e.g. Ramo, Whinnery, Van Duzer, "Fields and Waves in
//   Communication Electronics", Sect. 5.17).
#include <mesh_bem/kernel/bessel.hpp>
#include <mesh_bem/mesh/generators.hpp>
#include <mesh_bem/solver/eddy2d.hpp>

#include <cstdio>

using namespace mesh_tools::bem;

int main()
{
    const double radius = 0.005, sigma = 5.8e7; // a 10 mm copper conductor
    const double R_dc = 1.0 / (sigma * pi * radius * radius);
    auto mesh = std::make_shared<Mesh>(gen::circle(radius, 160));
    std::printf("%10s %10s %12s %12s %12s\n", "f [Hz]", "a/delta", "R/R_dc BEM", "R/R_dc exact", "L_int [nH/m]");
    for (double f : {10.0, 50.0, 200.0, 1e3, 5e3, 2e4, 1e5})
    {
        Eddy2DConfig config;
        config.frequency = f;
        config.conductors = {{.domain = 1, .sigma = sigma, .value = 1.0}};
        const Eddy2DResult result = solve_eddy2d(mesh, config);
        const double omega = 2 * pi * f;
        const cplx gamma = std::sqrt(cplx(0, omega * mu0 * sigma));
        cplx i0, i1;
        bessel_i01(gamma * radius, i0, i1);
        const cplx Z_internal = gamma * i0 / (2 * pi * radius * sigma * i1);
        // the computed Z contains the external inductance of our gauge, -mu0/(2 pi) ln(a)
        const double L_internal = (result.conductors[0].impedance.imag() / omega + mu0 / (2 * pi) * std::log(radius));
        std::printf("%10.0f %10.2f %12.5f %12.5f %12.3f\n", f, radius / std::sqrt(2 / (omega * mu0 * sigma)),
                    result.conductors[0].impedance.real() / R_dc, Z_internal.real() / R_dc, L_internal * 1e9);
    }
    std::printf("(DC internal inductance mu0/(8 pi) = %.3f nH/m)\n", mu0 / (8 * pi) * 1e9);
    return 0;
}

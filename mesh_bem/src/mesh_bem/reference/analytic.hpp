#pragma once
// Analytic reference solutions of the 3D eddy current problem, for error tables of the drivers
// (C++ and Python: mesh_bem.reference). Time factor exp(+i w t), k^2 = -i w mu sigma, Im k >= 0.
//
// Conducting, permeable sphere (radius a, centre 0) in a coaxial (z axis) source field with
// scalar potential psi_s = sum_l A_l r^l P_l(cos theta) (H_s = -grad psi_s) near the sphere.
// Outside, the reaction is psi_r = sum_l B_l r^(-l-1) P_l(cos theta) with
//   B_l = -A_l a^(2l+1) l (mu_r (l+1) - g_l) / ((l+1) (mu_r l + g_l)),
//   g_l = 1 + ka j_l'(ka) / j_l(ka)
// (continuity of H_t and mu H_n at r = a; mu_r = 1, l = 1 is Landau & Lifshitz, ECM Sect. 59).
// The time-averaged Ohmic losses are the inward Poynting flux through r = a:
//   P = 2 pi w mu0 sum_l Im(conj(A_l) B_l).
//
// Thin ring (torus, major radius R, minor radius r << R, r below the skin depth) in an axial
// uniform field H0: circuit law I = -i w mu0 H0 pi R^2 / (R_dc + i w L),
// R_dc = 2 pi R / (sigma pi r^2), L = mu0 R (ln(8R/r) - 7/4) (uniform current; Grover).
#include <mesh_bem/core/vec.hpp>

#include <vector>

namespace mesh_tools::bem::reference
{

struct SphereSolution
{
    double a = 0, sigma = 0, mu_r = 1, omega = 0, mu0 = 0;
    cplx k = 0;
    std::vector<cplx> A, B; // index l = 0 .. L (A[0] = B[0] = 0)

    // P = 2 pi w mu0 sum Im(conj(A_l) B_l) [W]
    double losses() const;
    // reaction potential and field H_r = -grad psi_r at points outside the sphere (r >= a)
    std::vector<cplx> psi_reaction(const std::vector<Vec3>& x) const;
    std::vector<CVec3> H_reaction(const std::vector<Vec3>& x) const;
    // tangential E (e_phi) and H (e_theta) on the sphere, at points projected onto r = a
    void surface_traces(const std::vector<Vec3>& x, std::vector<CVec3>& E_t, std::vector<CVec3>& H_t) const;
};

// a uniform field H0 e_z (A_1 = -H0)
SphereSolution sphere_in_uniform_field(double a, double sigma, double mu_r, double omega, cplx H0,
                                       double mu0 = 4e-7 * 3.14159265358979323846, int L = 1);
// a thin circular loop of radius R in the plane z = z0, centred on the axis, current I
// (counter-clockwise about +z); expansion valid for r < sqrt(R^2 + z0^2)
SphereSolution sphere_in_loop_coil(double a, double sigma, double mu_r, double omega, double R, double z0, cplx I,
                                   double mu0 = 4e-7 * 3.14159265358979323846, int L = 60);

struct RingCircuit
{
    cplx current = 0;  // [A], counter-clockwise about +z
    double losses = 0; // [W]
    double R_dc = 0, L = 0;
};
RingCircuit ring_in_axial_field(double R, double r, double sigma, double omega, cplx H0,
                                double mu0 = 4e-7 * 3.14159265358979323846);

} // namespace mesh_tools::bem::reference

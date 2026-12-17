#pragma once
// The H-psi driver of the 3D eddy current problem (frequency domain, exp(+i omega t)):
//
//   conductor c:  curl curl E - k_c^2 E = 0,  k_c^2 = -i omega mu_c sigma_c
//   air:          H = H_s - grad psi + sum_a I_a Z_a   (psi: reaction scalar potential)
//   interface:    n x H continuous, mu H.n continuous
//
// Unknowns on the conductor surfaces (normal into the air): e = n x E (RWG), psi (P1) and one
// net current I_a per handle. Equations:
//   Maxwell-Calderon identity of each conductor:  E_c e + (1/2 T + M_c) j = 0,
//       j = i omega mu_c h,  h = h_s - D0 psi + sum_a I_a Z_a   (tangential H as edge circulations)
//   exterior Laplace identity (hypersingular form):  W psi + (1/2 M + K)^T q = 0,
//       q = H_s.n + i/(omega mu0) div_Gamma e
//   per handle: Faraday's law along its outside-bounding loop pushed into the air (needs the
//       loop classification of mesh_proc and the source vector potential), or a prescribed
//       current (driven ring).
// Per conductor optionally the surface impedance condition e = -Z_s H_t instead of the
// Calderon identity. Voltage-driven wires by superposition (one solve per wire at unit current).
// Manual: chapter "Eddy currents in 3D: H-psi".
//
// This is a driver: it composes the building blocks (spaces, assemble(), sparse couplings,
// cohomology, solvers) into the formulation. Its result is a formulation-neutral EddySolution
// (surface traces), evaluated by eddy/solution.hpp.
#include <mesh_bem/eddy/solution.hpp>

namespace mesh_tools::bem
{

struct HPsiOptions
{
    // hmatrix = false: dense operators + LU (or the Schur complement if every conductor uses the
    // impedance condition); true: H-matrices (hopt) + GMRES with the near-field preconditioner
    SolverOptions solver{};
    double loop_offset = 0.01; // Faraday loops are pushed this far (x local mesh size) into the air
};

EddySolution eddy3d_hpsi(const Mesh& mesh, const EddyScene& scene, const HPsiOptions& options = {});

} // namespace mesh_tools::bem

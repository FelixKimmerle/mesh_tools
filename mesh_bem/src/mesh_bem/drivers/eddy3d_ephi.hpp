#pragma once
// The E-phi driver of the 3D eddy current problem: the E-based BEM-BEM coupling of Hiptmair,
// "Boundary element methods for eddy current computation" (2007), eq. (38) / (46)-(47); its Galerkin
// discretisation as in Mylonas, "Shape Optimization with Boundary Elements" (MSc thesis, ETH Zurich,
// 2015), eq. (2.26)-(2.28), (2.39)-(2.44). Frequency domain exp(+i omega t), kappa^2 = i omega mu_c sigma (k = i kappa).
//
// Unknowns on the conductor surfaces (normals into the air):
//   u       = gamma_t^- E (Whitney edge functions: RWG dofs read as circulations)
//   lambda' = mu0 / mu_c gamma_N^- E = T phi + Z alpha  (RWG coefficients): phi a surface stream
//             function (P1), alpha one weight per cohomology loop, all 2g dual cochains Z of
//             mesh_proc's surface_cohomology (no classification of the loops)
// System (N^kappa = -EFIE_k, A^kappa = EFIE_k / k^2, N0 = D^T V0 D, A0 = vector single layer,
// C = MFIE, Tt = [T | Z]):
//   [ N0 + N^kappa / mu_r     -MFIE^T Tt                   ] [ u ]   [  i w mu0 <H_s, f_i>       ]
//   [ Tt^T MFIE                Tt^T (A0 + mu_r A^kappa) Tt  ] [ y ] = [ -i w mu0 Tt^T <A_s, f_m> ]
//                              + alpha m m^T (one constant of phi per surface)
// The k = 0 operators couple all conductors (the air), the k_c operators act within conductor c.
// Traces of the formulation-neutral EddySolution: e = n x E = -u, h = i / (omega mu0) Tt y.
//
// Surface impedance condition (Conductor3D::impedance_bc, optional per conductor): the conductor's own
// terms are replaced by what its interior Calderon identities reduce to, 1/2 Mx lambda' (first row)
// and -1/2 Mx u (second row; Mx the twisted mass), and the Leontovich condition E_t = Z_s n x H,
// Z_s = sqrt(i omega mu_c / sigma) (M e = Z_s Mx h) turns the first into i omega mu0 / (2 Z_s) M u.
// Manual: chapter "Eddy currents in 3D: E-phi". Python: mesh_bem.drivers.eddy3d_ephi (same steps).
#include <mesh_bem/eddy/solution.hpp>

namespace mesh_tools::bem
{

struct EPhiOptions
{
    // hmatrix = false: dense operators + LU; true: H-matrices (hopt) + GMRES with the near-field
    // preconditioner
    SolverOptions solver{};
};

EddySolution eddy3d_ephi(const Mesh& mesh, const EddyScene& scene, const EPhiOptions& options = {});

} // namespace mesh_tools::bem

#pragma once
// The 2D eddy current driver: the physics of the scene as a scalar transmission problem for A_z,
// solved with the single-trace formulation (drivers/transmission_stf.hpp).
//
//   conductor k:  alpha = 1 / (mu0 mu_r),  k^2 = -i omega mu0 mu_r sigma (k = wavenumber_from_k2),
//                 a floating constant V_k / (i omega): fixed by the current I_k = -oint 1/mu dA/dn
//                 (the flux constraint), or prescribed by the voltage per metre V_k
//   air domain:   alpha = 1 / (mu0 mu_r,air), k = 0 (Laplace)
//   sources:      eddy2d_excitations (uniform field, line currents) as incident fields
//
// Then the conductor quantities and the output fields (finalize_eddy2d). Manual: chapter
// "Eddy currents in 2D". Python: mesh_bem.drivers.eddy2d (same steps).
#include <mesh_bem/drivers/transmission_stf.hpp>
#include <mesh_bem/eddy2d/solution.hpp>

namespace mesh_tools::bem
{

struct Eddy2DOptions
{
    SolverOptions solver{};
};

// the transmission domains of the scene (one per mesh domain, in the order of mesh.domains())
std::vector<TransmissionDomain> eddy2d_domains(const Mesh& mesh, const Eddy2DScene& scene);

Eddy2DSolution eddy2d(MeshPtr mesh, const Eddy2DScene& scene, const Eddy2DOptions& options = {});

} // namespace mesh_tools::bem

#pragma once
// The single-trace formulation (STF) of scalar transmission problems (2D and 3D), written out from
// the building blocks: von Petersdorff (1989); Claeys, Hiptmair, Jerez-Hanckes (2013).
//
// Unknowns are the traces on the skeleton (all cells): u in P1 and lambda = alpha dn u in P0
// (n the mesh normal of each cell). Each domain k contributes its Calderon identity on its own
// boundary (normals out of the domain), embedded into the skeleton by E_k = diag(P1_k, P0_k)
// (domain_traces: P0_k carries the cell signs S_k):
//
//   system = sum_k E_k [  a_k W_k     K_k^T     ] E_k^T     rhs = sum_k E_k [ -a_k <dn u_inc, v> ]
//                      [ -K_k         V_k / a_k ]                          [ -<u_inc, mu>      ]
//
// Testing "Dirichlet rows with Neumann functions" makes the identity terms of the two domains at
// an interface cancel. A floating constant c_k adds the column E_k [-a_k W_k 1; K_k 1 + 1/2 M 1]
// and the constraint row -sum_cells S_k |cell| lambda = flux (or moves a prescribed constant to
// the right-hand side). Manual: chapter "Transmission problems". Python:
// mesh_bem.drivers.transmission_stf (same steps).
#include <mesh_bem/transmission/problem.hpp>

namespace mesh_tools::bem
{

struct TransmissionOptions
{
    // hmatrix = false: dense operators + LU; true: H-matrices (hopt) + GMRES with the near-field
    // preconditioner
    SolverOptions solver{};
};

TransmissionResult transmission_stf(MeshPtr mesh, const std::vector<TransmissionDomain>& domains,
                                    const std::vector<Excitation>& excitations,
                                    const TransmissionOptions& options = {});

} // namespace mesh_tools::bem

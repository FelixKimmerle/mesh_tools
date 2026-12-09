#pragma once
// Scalar transmission problems on any number of subdomains (2D and 3D), solved with the
// single-trace formulation (STF).
//
// In every domain D_k:      -div(alpha_k grad u) - alpha_k k_k^2 u = 0
// across every interface:   u continuous,  alpha dn u continuous
// excitation:               u = u_inc + u_scat in the domain(s) holding the sources
//
// Unknowns are the traces on the skeleton (all cells): u in P1 and the flux
// lambda = alpha dn u in P0 (n = the mesh normal of each cell). Each domain contributes
// its Calderón identity; testing "Dirichlet rows with Neumann functions" makes the
// identity terms of the two domains at an interface cancel, leaving the classic STF
// system ( von Petersdorff 1989; Claeys, Hiptmair, Jerez-Hanckes 2013 ):
//
//   [  sum_k a_k W_k        sum_k K_k^T S_k      ] [u     ]   [ f_v  ]
//   [ -sum_k S_k K_k        sum_k S_k V_k S_k/a_k ] [lambda] = [ f_mu ]
//
// with all operators of domain k computed with its outward normal and S_k = diag(+-1)
// the cell orientation relative to domain k. See mesh_bem/doc/manual (chapter "Transmission problems").
//
// "Floating constants": a domain may carry an unknown additive constant c_k (u = c_k +
// solution of the homogeneous PDE), fixed by a linear constraint on its flux. The 2D eddy
// current solver uses this for the source voltage of each conductor.
#include <mesh_bem/assembly/evaluator.hpp>
#include <mesh_bem/hmatrix/hmatrix.hpp>
#include <mesh_bem/io/fields.hpp>
#include <mesh_bem/linalg/gmres.hpp>

#include <functional>
#include <optional>

namespace mesh_tools::bem
{

struct TransmissionDomain
{
    int id = 0;
    double alpha = 1.0; // coefficient (e.g. 1/mu, mu, epsilon)
    cplx k = 0.0;       // wave number; 0: Laplace kernel
    // optional unknown constant with the constraint  -sum_cells int (alpha dn_k u) = flux
    // (dn_k: outward normal of this domain); for 2D eddy currents the flux is the current
    bool floating_constant = false;
    std::optional<cplx> constant; // prescribed constant (then no constraint)
    cplx flux = 0.0;              // prescribed total outward... see above
};

// incident field, defined in one domain; must solve that domain's PDE outside of it
struct Excitation
{
    int domain = 0;
    std::function<cplx(const Vec3&)> u;
    std::function<CVec3(const Vec3&)> grad; // gradient of u
};

struct SolverOptions
{
    bool hmatrix = false; // false: dense matrices + LU; true: H-matrices + GMRES
    HMatrixOptions hopt{};
    GmresOptions gopt{};
    QuadOptions quad{};
    bool verbose = false;
    // GMRES preconditioner (H-matrix path): "ilu" incomplete LU of the near field,
    // "lu" sparse LU of the near field, "none"
    std::string preconditioner = "ilu";
    // near-field entries below preconditioner_drop * sqrt(|a_ii a_jj|) are left out of the
    // preconditioner (0: keep the whole near field)
    double preconditioner_drop = 1e-3;
};

struct TransmissionResult
{
    SpacePtr p1, p0;          // skeleton spaces of the traces
    std::vector<cplx> u;      // Dirichlet trace (P1)
    std::vector<cplx> lambda; // alpha dn u (P0, mesh normal)
    std::vector<int> domain_ids;
    std::vector<cplx> constants; // per domain (0 if none)
    int iterations = 0;
    double residual = 0;
    double assembly_seconds = 0, solve_seconds = 0;
    int unknowns = 0;
};

TransmissionResult solve_transmission(MeshPtr mesh, const std::vector<TransmissionDomain>& domains,
                                      const std::vector<Excitation>& excitations, const SolverOptions& opt = {});

// u at points inside domain `domain_id` (representation formula + incident field + constant)
std::vector<cplx> evaluate_in_domain(const TransmissionResult& r, MeshPtr mesh,
                                     const std::vector<TransmissionDomain>& domains,
                                     const std::vector<Excitation>& excitations, int domain_id,
                                     const std::vector<Vec3>& points);

// grad u at points of a domain (2D: from the gradients of the layer potentials, using
// grad D(u) = R grad S(du/ds) + k^2 S(u n) with R(v) = (v_y, -v_x), see the manual)
std::vector<CVec3> evaluate_gradient_in_domain(const TransmissionResult& r, MeshPtr mesh,
                                               const std::vector<TransmissionDomain>& domains,
                                               const std::vector<Excitation>& excitations, int domain_id,
                                               const std::vector<Vec3>& points);

// nodal / cell fields of the traces for output
Fields trace_fields(const TransmissionResult& r, const std::string& u_name = "u",
                    const std::string& flux_name = "flux");

// Per-domain boundary meshes with outward normals (cells of the boundary of `id`, flipped
// where needed) and the map back to the original cell ids.
struct DomainBoundary
{
    MeshPtr mesh;
    std::vector<int> cell_ids; // original cell of each boundary cell
    std::vector<int> sign;     // +1: original normal points out of the domain
};
DomainBoundary domain_boundary(const Mesh& m, int id);

} // namespace mesh_tools::bem

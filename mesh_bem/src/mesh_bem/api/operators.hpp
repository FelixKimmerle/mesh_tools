#pragma once
// Operator-level API: the Galerkin matrices of the boundary integral operators and the
// sparse matrices that couple them, for writing a formulation outside the library (in
// consumer C++ or, through the Python bindings, in Python). The library's own solvers
// (solve_eddy3d, ...) are built from the same pieces.
//
// Spaces (space/space.hpp): P0 (one dof per cell), P1 (per node), RWG (per interior edge,
// div-conforming; the dof is the flux through the edge). The same edge dofs read as
// tangential circulations along the edges describe the curl-conforming Whitney space
// n x RWG; the twisted mass matrix pairs the two.
//
// Kernels: k = 0 is Laplace, G = 1 / (4 pi r); otherwise Helmholtz, G = exp(i k r) / (4 pi r)
// with Im k >= 0. For a conductor with skin depth (kappa^2 = i w sigma mu, G = exp(-kappa r) / (4 pi r)),
// use k = wavenumber_from_k2(-i w sigma mu), i.e. k = i kappa.
//
// Operators (op names: operator_kind_from_string), with G = G_k:
//   single_layer (V)            <G phi, psi>                         P0 / P1
//   double_layer (K)            <dG/dn_y phi, psi>                   P0 x P1 (test x trial)
//   adjoint_double_layer (Kp)   <dG/dn_x phi, psi>
//   hypersingular (W)           <G (curl phi . curl psi - k^2 n_x.n_y phi psi)>   P1
//   vector_single_layer         <G phi . psi>                        RWG
//   maxwell_efie                <G (k^2 phi . psi - div phi div psi)>  RWG
//   maxwell_mfie                <grad_x G . (psi(y) x phi(x))>        RWG
#include <mesh_bem/assembly/evaluator.hpp>
#include <mesh_bem/hmatrix/hmatrix.hpp>
#include <mesh_bem/sources/field_sources.hpp>
#include <mesh_bem/topology/cohomology.hpp>

#include <array>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace mesh_tools::bem
{

// the evaluator of an operator (Laplace if k == 0); dense(), block(), or an HMatrix from it
EvaluatorPtr<cplx> galerkin_operator(OperatorKind op, SpacePtr test, SpacePtr trial, cplx k = 0,
                                     const QuadOptions& quad = {});
// the dense Galerkin matrix (test dofs x trial dofs)
Matrix<cplx> assemble_dense(OperatorKind op, SpacePtr test, SpacePtr trial, cplx k = 0, const QuadOptions& quad = {});
// the same compressed (H-matrix, ACA): apply() costs O(n log n)
std::shared_ptr<HMatrix<cplx>> assemble_hmatrix(OperatorKind op, SpacePtr test, SpacePtr trial, cplx k = 0,
                                                const HMatrixOptions& h = {}, const QuadOptions& quad = {});

// --- how an operator is stored: dense, or an H-matrix (cluster tree, eta-admissibility, ACA
//     with QR/SVD recompression in the admissible blocks) ---
struct Compression
{
    enum class Kind
    {
        Dense,
        HMatrix
    };
    Kind kind = Kind::HMatrix;
    HMatrixOptions hmatrix{};

    static Compression dense()
    {
        return {Kind::Dense, {}};
    }
    static Compression hmat(const HMatrixOptions& o = {})
    {
        return {Kind::HMatrix, o};
    }
};

// the operator as a composable linear operator (linalg/linear_operator.hpp), stored as chosen:
// dense (apply, apply_transpose, dense) or H-matrix (apply, apply_transpose, near_field)
OpPtr<cplx> assemble(OperatorKind op, SpacePtr test, SpacePtr trial, cplx k, const Compression& compression,
                     const QuadOptions& quad = {});
// triplets (real) as a composable sparse operator
OpPtr<cplx> sparse(const Triplets& t);

// --- sparse coupling matrices (all spaces on the same mesh and topology) ---

// <phi_i, psi_j> (scalar spaces, RWG . RWG), or <phi_i, psi_j x n> for RWG x RWG `twisted`
Triplets mass(const Space& test, const Space& trial, bool twisted = false);
// surface gradient of P1 as edge circulations (rwg dofs x p1 dofs): psi(n1) - psi(n0) per
// edge n0 < n1. With the RWG dofs read as Whitney circulations: grad_G psi = sum_e (T psi)_e w_e;
// n x grad_G psi = -curl_G psi lies in RWG with the same coefficients up to the sign.
Triplets gradient_matrix(const Space& p1, const Space& rwg);
// surface divergence (p0 dofs x rwg dofs): div_G f_e = sign / area on each cell of the edge.
// divergence_matrix * gradient_matrix = 0 is the discrete div curl = 0 (on rotated fields).
Triplets divergence_matrix(const Space& rwg, const Space& p0);
// the components d = 0, 1, 2 of the (cell-constant) surface curls of the P1 hat functions,
// p0 dofs x p1 dofs, triangles only: W_Laplace = sum_d C_d^T V_P0 C_d.
std::array<Triplets, 3> surface_curl_matrices(const Space& p1, const Space& p0);
// integrals of the basis functions (P0 / P1): <phi_i, 1>, e.g. for a mean-value constraint
std::vector<double> basis_integrals(const Space& s);

// --- data of a prescribed field ---

// a field evaluated at many points at once (cheap from Python: one call per batch)
using BatchFieldFn = std::function<void(std::span<const Vec3> x, std::span<CVec3> values)>;
BatchFieldFn batch(FieldFn f);
// Biot–Savart magnetic field H [A/m] of all Seg2 cells of a line mesh
FieldFn line_mesh_coil_field(const Mesh& line_mesh, cplx current = 1.0);
// circulation of F along each RWG dof's edge, oriented n0 -> n1 (Gauss, `order` points)
std::vector<cplx> edge_circulations(const Space& rwg, const BatchFieldFn& F, int order = 4);
// mean normal component F.n per cell (P0 coefficients of the L2 projection of F.n)
std::vector<cplx> normal_components(const Space& p0, const BatchFieldFn& F);
// tangential trace n x F x n paired with the RWG functions: <F, f_j> (Galerkin load vector)
std::vector<cplx> tangential_load(const Space& rwg, const BatchFieldFn& F);
// a scalar field at many points at once
using ScalarBatchFn = std::function<void(std::span<const Vec3> x, std::span<cplx> values)>;
ScalarBatchFn scalar_batch(std::function<cplx(const Vec3&)> f);
// <f, phi_j> for the functions phi_j of a scalar space (P0 / P1; segments, triangles, quads)
std::vector<cplx> scalar_load(const Space& s, const ScalarBatchFn& f);
// <F . n, phi_j>: the normal component of a vector field (for F = grad u the normal derivative,
// n the mesh normal) paired with the functions of a scalar space
std::vector<cplx> normal_load(const Space& s, const BatchFieldFn& F);

// --- topology ---

// the dual cochains of a cohomology basis as RWG coefficients, rwg dofs x 2g: column i holds
// z_i on the edge of each dof (edges oriented n0 < n1, as gradient_matrix). Read as Whitney
// circulations the columns are closed, non-exact fields; read as RWG fluxes they are
// divergence free (the "current sheets" of the E-based eddy current coupling).
Triplets cochain_matrix(const SurfaceCohomology& coh, const Space& rwg);

// vector potential A of all line (Seg2) cells of a mesh carrying `current`, with curl A = H
// (no mu0: the physical vector potential is mu0 times this)
FieldFn line_mesh_coil_potential(const Mesh& line_mesh, cplx current = 1.0);

// The cohomology fields Z_a (one per handle a = 1..g of the closed surface) as edge
// circulations on the RWG dofs: closed, with period 1 on the inside-bounding loop a and 0
// on the outside-bounding loops. Together with gradients they span the curl-free tangential
// fields (discrete Hodge decomposition). Also returns the generators (`coh`) and their
// classification (`loops`: the outside-bounding loops for Faraday's law).
std::vector<std::vector<double>> handle_fields(const Space& rwg, SurfaceCohomology* coh = nullptr,
                                               LoopClassification* loops = nullptr);

} // namespace mesh_tools::bem

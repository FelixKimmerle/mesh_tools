// solve_eddy3d: assembly and solution of the 3D eddy current problem (E-psi formulation).
// See eddy3d.hpp for the equations and the manual (chapter "Eddy currents in 3D").
//
// The steps, one function each, share the System below:
//   1. setup_surfaces      the conductor surfaces (oriented into the air), spaces P1 / P0 / RWG
//   2. source_data         edge circulations h_s and normal components q_s of the source field
//   3. handle_fields       cohomology of the surfaces: the current fields Z_a of the handles
//   4. assemble_laplace    the air part (psi): W + stabilisation, B = (1/2 M + K)^T, its rhs
//      assemble_conductor  per conductor: Maxwell operators (or the impedance condition), D0, Dv
//      assemble_handles    rows / columns of the handle currents (vector potentials, Faraday)
//      full_operator       the block system plus the handle couplings as one operator
//   5. solve               dense LU, Schur complement (impedance conductors only) or GMRES
//   6. derived_quantities  dn psi, tangential H, losses;  output_fields  fields for the VTU
#include "eddy3d.hpp"

#include <mesh_bem/api/operators.hpp>
#include <mesh_bem/assembly/basis.hpp>
#include <mesh_bem/assembly/potential.hpp>
#include <mesh_bem/core/profile.hpp>
#include <mesh_bem/kernel/kernels.hpp>
#include <mesh_bem/quadrature/rules.hpp>
#include <mesh_bem/topology/cohomology.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <numeric>

namespace mesh_tools::bem
{

namespace
{
using clock = std::chrono::steady_clock;
double seconds_since(clock::time_point t)
{
    return std::chrono::duration<double>(clock::now() - t).count();
}

OpPtr<cplx> assemble_op(EvaluatorPtr<cplx> e, const SolverOptions& opt)
{
    if (opt.hmatrix)
    {
        return hmatrix_operator<cplx>(std::make_shared<HMatrix<cplx>>(e, opt.hopt));
    }
    return dense_operator<cplx>(std::make_shared<Matrix<cplx>>(e->dense()));
}

OpPtr<cplx> sparse_op(const Triplets& t, bool transpose = false)
{
    std::vector<cplx> v(t.v.begin(), t.v.end());
    auto A = std::make_shared<SparseMatrix<cplx>>(SparseMatrix<cplx>::from_triplets(t.rows, t.cols, t.r, t.c, v));
    return sparse_operator<cplx>(A, transpose);
}

// W = sum_d C_d^T V0 C_d with C_d the components of the cell-constant surface curls of the
// P1 hat functions (surface_curl_matrices): V0 integrates indicator functions, so
// <curl phi_i, V curl phi_j> = sum_d (C_d^T V0 C_d)_ij.
OpPtr<cplx> laplace_hypersingular_from_single_layer(const Space& p1, const Space& p0, OpPtr<cplx> V0)
{
    const auto C = surface_curl_matrices(p1, p0);
    std::vector<std::pair<cplx, OpPtr<cplx>>> terms;
    for (int d = 0; d < 3; ++d)
    {
        terms.push_back({1.0, product<cplx>(sparse_op(C[d], /*transpose=*/true), product<cplx>(V0, sparse_op(C[d])))});
    }
    return sum<cplx>(terms);
}

// value of a RWG field at the center of each cell (vector per cell)
std::vector<cplx> rwg_cell_vectors(const Space& s, const std::vector<cplx>& coeff, size_t ncells)
{
    std::vector<cplx> out(3 * ncells, 0.0);
    const Mesh& m = *s.mesh;
    for (size_t k = 0; k < s.cells.size(); ++k)
    {
        const int c = s.cells[k];
        const LocalBasis lb = local_basis(s, int(k));
        BasisAt b;
        CVec3 v{};
        if (m.types[c] == CellType::Tri3)
        {
            const auto g = cell_geo<Tri3>(m, c);
            const Vec2 xi = vec2(1.0 / 3, 1.0 / 3);
            eval_basis<Tri3>(lb, xi, g.eval(xi), b);
        }
        else
        {
            const auto g = cell_geo<Quad4>(m, c);
            const Vec2 xi = vec2(0.5, 0.5);
            eval_basis<Quad4>(lb, xi, g.eval(xi), b);
        }
        for (int j = 0; j < lb.n; ++j)
        {
            if (lb.dof[j] >= 0)
            {
                for (int d = 0; d < 3; ++d)
                {
                    v[d] += coeff[lb.dof[j]] * b.vec[j][d];
                }
            }
        }
        for (int d = 0; d < 3; ++d)
        {
            out[3 * c + d] = v[d];
        }
    }
    return out;
}
} // namespace

namespace
{

// Everything the steps share. Unknowns: [e_1 ... e_C | psi | I_1 ... I_G] (RWG coefficients
// of n x E per conductor, the air potential at the P1 nodes, the handle currents).
struct System
{
    const Eddy3DConfig& cfg;
    Eddy3DResult& r;
    clock::time_point t0 = clock::now();
    double w = 0; // omega

    std::shared_ptr<Mesh> surf;
    std::shared_ptr<Topology> topo;
    std::vector<std::vector<int>> cells_of; // surface cells per conductor
    std::vector<int> p1_of_node;            // mesh node -> P1 dof
    size_t ncond = 0;
    int nv = 0, nc = 0, ne = 0, G = 0, N = 0; // P1, P0, RWG (all conductors), handles, total

    std::vector<cplx> hs, qs; // source: edge circulations (per RWG dof), normal components (per cell)
    SurfaceCohomology coh;
    LoopClassification loops; // of coh.generators
    std::vector<std::vector<cplx>> Z; // handle current fields on the RWG dofs

    std::vector<std::vector<OpPtr<cplx>>> blocks; // (ncond + 1)^2 operator blocks
    OpPtr<cplx> B;                                // (1/2 M01 + K)^T : P0 -> P1
    // the right-hand side as a linear function of the source data (rhs_for): conductor rows
    // rhs_e = factor * op(h_s), handle rows from h_s and the source flux along the loops
    std::vector<OpPtr<cplx>> rhs_e_op;
    std::vector<cplx> rhs_e_factor;
    std::vector<std::vector<cplx>> faraday_hs;                // per handle row: coefficients of h_s
    std::vector<std::vector<Vec3>> faraday_pts, faraday_dls; // per handle row: line quadrature
    std::vector<int> driven_handle;                          // handle rows with a prescribed current
    std::vector<cplx> driven_current;
    std::vector<cplx> rhs;
    Matrix<cplx> Icols, Irows; // dense couplings of the handle currents: N x G and G x N

    const Mesh& mesh() const
    {
        return *surf;
    }
};

// 1. the conductor surfaces, oriented into the air, as one mesh (same node numbers)
void setup_surfaces(System& S, const Mesh& in)
{
    const auto& cfg = S.cfg;
    auto& r = S.r;
    S.surf = std::make_shared<Mesh>();
    S.surf->dim = 3;
    S.surf->nodes = in.nodes;
    S.ncond = cfg.conductors.size();
    S.cells_of.assign(S.ncond, {});
    for (size_t c = 0; c < S.ncond; ++c)
    {
        const DomainBoundary b = domain_boundary(in, cfg.conductors[c].domain);
        MESH_BEM_CHECK(!b.cell_ids.empty(), "conductor domain without boundary cells");
        for (size_t k = 0; k < b.mesh->num_cells(); ++k)
        {
            MESH_BEM_CHECK(b.mesh->dom_plus[k] == cfg.air_domain,
                           "every conductor must be surrounded by air (touching conductors are not supported yet)");
            S.cells_of[c].push_back(int(S.surf->num_cells()));
            S.surf->add_cell(b.mesh->types[k], b.mesh->cells[k], cfg.conductors[c].domain, cfg.air_domain);
        }
    }
    r.surface = S.surf;
    S.topo = std::make_shared<Topology>(build_topology(S.mesh()));
    MESH_BEM_CHECK(S.topo->boundary_edges.empty(), "conductor surfaces must be closed");
    r.p1 = make_space(S.surf, SpaceKind::P1, {}, S.topo);
    r.p0 = make_space(S.surf, SpaceKind::P0, {}, S.topo);
    S.nv = r.p1->ndofs;
    S.nc = r.p0->ndofs;
    S.p1_of_node.assign(S.mesh().num_nodes(), -1);
    for (int i = 0; i < S.nv; ++i)
    {
        S.p1_of_node[r.p1->parent_id[i]] = i;
    }
    S.ne = 0;
    for (size_t c = 0; c < S.ncond; ++c)
    {
        r.rwg.push_back(make_space(S.surf, SpaceKind::RWG, S.cells_of[c], S.topo));
        r.rwg_offset.push_back(S.ne);
        S.ne += r.rwg.back()->ndofs;
    }
}

// 2. source data: edge circulations h_s (per RWG dof) and normal component q_s (P0)
void source_data(const System& S, const FieldFn& field, std::vector<cplx>& hs, std::vector<cplx>& qs)
{
    const auto& r = S.r;
    const BatchFieldFn H = batch(field);
    hs.assign(S.ne, 0.0);
    for (size_t c = 0; c < S.ncond; ++c)
    {
        const auto h = edge_circulations(*r.rwg[c], H);
        std::copy(h.begin(), h.end(), hs.begin() + r.rwg_offset[c]);
    }
    qs = normal_components(*r.p0, H); // cell means (P0 coefficients of the L2 projection)
}

// 3. topology: handles of the conductors (cohomology of the surfaces) and their current
//    fields restricted to the RWG dofs (per conductor, concatenated)
void handle_fields(System& S)
{
    {
        profile::Scope s("cohomology");
        S.coh = surface_cohomology(S.mesh(), *S.topo);
        S.loops = classify_loops(S.mesh(), *S.topo, S.coh);
    }
    S.G = S.coh.genus;
    S.r.genus = S.G;
    S.Z.assign(S.G, std::vector<cplx>(S.ne, 0.0));
    for (int a = 0; a < S.G; ++a)
    {
        for (size_t c = 0; c < S.ncond; ++c)
        {
            for (int i = 0; i < S.r.rwg[c]->ndofs; ++i)
            {
                S.Z[a][S.r.rwg_offset[c] + i] = S.loops.current_fields[a].value[S.r.rwg[c]->parent_id[i]];
            }
        }
    }
    S.N = S.ne + S.nv + S.G;
    S.r.unknowns = S.N;
    S.rhs_e_op.assign(S.ncond, nullptr);
    S.rhs_e_factor.assign(S.ncond, 0.0);
    S.blocks.assign(S.ncond + 1, std::vector<OpPtr<cplx>>(S.ncond + 1));
    S.Icols = Matrix<cplx>(S.N, S.G);
    S.Irows = Matrix<cplx>(S.G, S.N);
}

// W + alpha sum_c m_c m_c^T: removes the constant null space of psi, one constant per connected
// surface c (the rows of W sum to zero on each); m_c: the integrals of the P1 functions on c.
// One term for all surfaces together would leave the differences of the constants free.
OpPtr<cplx> stabilised(OpPtr<cplx> W, const std::vector<cplx>& mvec, const std::vector<int>& comp, int ncomp)
{
    const int nv = int(mvec.size());
    // weight of the stabilisation: the size of the diagonal of W
    double scale = 0;
    std::vector<cplx> ei(nv, 0.0), wi(nv);
    for (int i = 0; i < std::min(nv, 8); ++i)
    {
        ei[i] = 1.0;
        W->apply(ei.data(), wi.data());
        scale = std::max(scale, std::abs(wi[i]));
        ei[i] = 0.0;
    }
    double mm = 0;
    for (auto v : mvec)
    {
        mm += std::norm(v);
    }
    const double alpha = scale / mm * nv;
    auto stab = std::make_shared<LinearOperator<cplx>>();
    stab->rows = stab->cols = nv;
    // its near field: the diagonal (keeps the near-field matrix regular)
    stab->near_field = [mvec, alpha, nv] {
        SparseEntries<cplx> e;
        e.rows = e.cols = nv;
        for (int i = 0; i < nv; ++i)
        {
            e.add(i, i, alpha * mvec[i] * mvec[i]);
        }
        return e;
    };
    stab->dense = [mvec, comp, alpha, nv] {
        Matrix<cplx> M(nv, nv);
        for (int j = 0; j < nv; ++j)
        {
            for (int i = 0; i < nv; ++i)
            {
                M(i, j) = comp[i] == comp[j] ? alpha * mvec[i] * mvec[j] : cplx(0.0);
            }
        }
        return M;
    };
    stab->apply = [mvec, comp, alpha, nv, ncomp](const cplx* x, cplx* y) {
        std::vector<cplx> s(ncomp, 0.0);
        for (int i = 0; i < nv; ++i)
        {
            s[comp[i]] += mvec[i] * x[i];
        }
        for (int i = 0; i < nv; ++i)
        {
            y[i] = alpha * mvec[i] * s[comp[i]];
        }
    };
    return sum<cplx>({{1.0, W}, {1.0, stab}});
}

// 4a. the Laplace part (all conductor surfaces together): the psi block, B and the psi rhs
void assemble_laplace(System& S)
{
    const auto& cfg = S.cfg;
    auto& r = S.r;
    const Mesh& m = S.mesh();
    OperatorSpec ls;
    ls.quad = cfg.solver.quad;
    // W: hypersingular operator. H-matrix path on triangles: through the single layer of
    // piecewise constants, W = sum_d C_d^T V0 C_d (integration by parts, Nedelec 1982; C_d
    // the d-th component of the constant surface curl of each P1 hat function per cell).
    // The P0 near field covers exactly the close cell pairs (P1 vertex clusters drag in
    // a halo of neighbouring cells), and each pair needs one kernel integral, not nine.
    OpPtr<cplx> W;
    const bool all_triangles =
        std::all_of(m.types.begin(), m.types.end(), [](CellType t) { return t == CellType::Tri3; });
    if (cfg.solver.hmatrix && all_triangles)
    {
        ls.op = OperatorKind::SingleLayer;
        auto V0 = assemble_op(make_complex_operator(ls, r.p0, r.p0), cfg.solver);
        W = laplace_hypersingular_from_single_layer(*r.p1, *r.p0, V0);
    }
    else
    {
        ls.op = OperatorKind::Hypersingular;
        W = assemble_op(make_complex_operator(ls, r.p1, r.p1), cfg.solver);
    }
    ls.op = OperatorKind::DoubleLayer;
    std::shared_ptr<HMatrix<cplx>> K_hmatrix; // kept to apply K^T without a second assembly
    OpPtr<cplx> K;                            // P0 x P1
    if (cfg.solver.hmatrix)
    {
        K_hmatrix = std::make_shared<HMatrix<cplx>>(make_complex_operator(ls, r.p0, r.p1), cfg.solver.hopt);
        K = hmatrix_operator<cplx>(K_hmatrix);
    }
    else
    {
        K = assemble_op(make_complex_operator(ls, r.p0, r.p1), cfg.solver);
    }
    const auto M01 = mass_matrix(*r.p0, *r.p1);
    // B = (1/2 M01 + K)^T : P0 -> P1. Dense: transpose the matrix; H-matrix path: apply the
    // H-matrix of K transposed (the adjoint double layer K' is the same bilinear form,
    // <K' t, v> = <t, K v>, so it needs no assembly of its own)
    Triplets M10 = M01; // the transposed mass matrix
    std::swap(M10.rows, M10.cols);
    std::swap(M10.r, M10.c);
    if (cfg.solver.hmatrix)
    {
        S.B = sum<cplx>({{0.5, sparse_op(M10)}, {1.0, hmatrix_transpose_operator<cplx>(K_hmatrix)}});
    }
    else
    {
        auto KM = sum<cplx>({{0.5, sparse_op(M01)}, {1.0, K}});
        S.B = dense_operator<cplx>(std::make_shared<Matrix<cplx>>(transpose(to_dense(*KM))));
    }
    std::vector<cplx> mvec(S.nv, 0.0); // integrals of the P1 hat functions
    std::vector<int> comp(S.nv, 0);     // connected surface of each P1 dof
    for (size_t t = 0; t < M01.v.size(); ++t)
    {
        mvec[M01.c[t]] += M01.v[t];
        comp[M01.c[t]] = S.topo->component[r.p0->cells[M01.r[t]]];
    }
    S.blocks[S.ncond][S.ncond] = stabilised(W, mvec, comp, S.topo->num_components);
}

// 4b. conductor c: its row and column of the block system
void assemble_conductor(System& S, size_t c)
{
    const auto& cfg = S.cfg;
    auto& r = S.r;
    const double w = S.w;
    const auto& cd = cfg.conductors[c];
    const double mu = mu0 * cd.mu_r;
    const cplx k = wavenumber_from_k2(cplx(0, -w * mu * cd.sigma));
    const auto& R = r.rwg[c];
    const int n = R->ndofs, off = r.rwg_offset[c];
    // D0: P1 -> RWG edges (n0 < n1): +1 at n1, -1 at n0
    auto D0 = sparse_op(gradient_matrix(*r.p1, *R));
    auto Tw = sparse_op(mass_matrix(*R, *R, /*twisted=*/true));
    std::vector<cplx> tmp(n);
    if (cd.impedance_bc)
    {
        // Surface impedance (Leontovich) condition E_t = Z_s n x H, Z_s = sqrt(i w mu / sigma):
        // e = n x E = -Z_s H_t. With H_t = sum_j h_j w_j (Whitney edge functions
        // w_j = n x f_j) its Galerkin projection onto RWG is  M e = Z_s T h  (M: RWG mass
        // matrix, T: twisted mass), h = h_s - D0 psi + sum_a I_a Z_a. Sparse, local: the
        // conductor's Maxwell operators are not needed.
        const cplx Zs = std::sqrt(cplx(0, w * mu / cd.sigma));
        S.blocks[c][c] = sparse_op(mass_matrix(*R, *R));
        S.blocks[c][S.ncond] = sum<cplx>({{Zs, product<cplx>(Tw, D0)}});
        S.rhs_e_op[c] = Tw;
        S.rhs_e_factor[c] = Zs;
        for (int a = 0; a < S.G; ++a)
        {
            std::vector<cplx> za(S.Z[a].begin() + off, S.Z[a].begin() + off + n);
            Tw->apply(za.data(), tmp.data());
            for (int i = 0; i < n; ++i)
            {
                S.Icols(off + i, a) -= Zs * tmp[i];
            }
        }
    }
    else
    {
        OperatorSpec ms;
        ms.quad = cfg.solver.quad;
        ms.k = k;
        ms.kernel = KernelKind::Helmholtz;
        ms.op = OperatorKind::MaxwellEFIE;
        auto E = assemble_op(make_complex_operator(ms, R, R), cfg.solver);
        ms.op = OperatorKind::MaxwellMFIE;
        auto Mf = assemble_op(make_complex_operator(ms, R, R), cfg.solver);
        // A_c = 1/2 T + M  (the factor of j);  j = i w mu (h_s - D0 psi)
        auto Ac = sum<cplx>({{0.5, Tw}, {1.0, Mf}});
        const cplx iwmu = cplx(0, w * mu);
        S.blocks[c][c] = E;
        S.blocks[c][S.ncond] = sum<cplx>({{-iwmu, product<cplx>(Ac, D0)}});
        S.rhs_e_op[c] = Ac;
        S.rhs_e_factor[c] = -iwmu;
        // handle currents: j contains i w mu I_a Z_a
        for (int a = 0; a < S.G; ++a)
        {
            std::vector<cplx> za(S.Z[a].begin() + off, S.Z[a].begin() + off + n);
            Ac->apply(za.data(), tmp.data());
            for (int i = 0; i < n; ++i)
            {
                S.Icols(off + i, a) += iwmu * tmp[i];
            }
        }
    }
    // Dv: RWG -> P0, surface divergence (sign / area per cell)
    auto Dv = sparse_op(divergence_matrix(*R, *r.p0));
    S.blocks[S.ncond][c] = sum<cplx>({{cplx(0, 1.0 / (w * mu0)), product<cplx>(S.B, Dv)}});
    if (cfg.solver.verbose)
    {
        std::printf("  conductor %d: %d RWG dofs, %.2fs\n", cd.domain, n, seconds_since(S.t0));
    }
}

// 4c. the handle currents (genus > 0): their columns through the vector single layer, and one
//     row per handle: Faraday's law along its outside-bounding loop, pushed into the air
void assemble_handles(System& S)
{
    if (S.G == 0)
    {
        return;
    }
    const auto& cfg = S.cfg;
    const auto& r = S.r;
    const Mesh& m = S.mesh();
    const int ne = S.ne, nv = S.nv, G = S.G;
    S.faraday_hs.assign(G, std::vector<cplx>(ne, 0.0));
    S.faraday_pts.assign(G, {});
    S.faraday_dls.assign(G, {});
    // all RWG dofs of all conductors in one space (for the Laplace vector potentials)
    std::vector<int> all_cells;
    for (const auto& cl : S.cells_of)
    {
        all_cells.insert(all_cells.end(), cl.begin(), cl.end());
    }
    auto R = make_space(S.surf, SpaceKind::RWG, all_cells, S.topo);
    // map: dof of R -> position in the concatenated e / h vectors (via the edge id)
    std::vector<int> pos_of_edge(S.topo->edges.size(), -1);
    for (size_t c = 0; c < S.ncond; ++c)
    {
        for (int i = 0; i < r.rwg[c]->ndofs; ++i)
        {
            pos_of_edge[r.rwg[c]->parent_id[i]] = r.rwg_offset[c] + i;
        }
    }
    std::vector<int> pos(R->ndofs);
    for (int i = 0; i < R->ndofs; ++i)
    {
        pos[i] = pos_of_edge[R->parent_id[i]];
    }
    // D0 as a dense helper: (D0 psi)_e = psi(n1) - psi(n0)
    auto edge_nodes = [&](int k) { return S.topo->edges[R->parent_id[k]]; };

    // Eq. B: the hypersingular term is  D0^T V_vec (D0 psi - sum_a I_a Z_a);
    // column of I_a: -D0^T V_vec Z_a, with V_vec the Laplace vector single layer
    OperatorSpec vs;
    vs.op = OperatorKind::VectorSingleLayer;
    vs.quad = cfg.solver.quad;
    auto Vvec = make_complex_operator(vs, R, R);
    for (int a = 0; a < G; ++a)
    {
        std::vector<int> support, all(R->ndofs);
        std::iota(all.begin(), all.end(), 0);
        std::vector<cplx> zs;
        for (int k = 0; k < R->ndofs; ++k)
        {
            if (S.Z[a][pos[k]] != 0.0)
            {
                support.push_back(k), zs.push_back(S.Z[a][pos[k]]);
            }
        }
        Matrix<cplx> blk(R->ndofs, int(support.size()));
        Vvec->block(all, support, blk.data.data());
        std::vector<cplx> vz(R->ndofs, 0.0);
        gemv(blk, zs.data(), vz.data());
        for (int k = 0; k < R->ndofs; ++k)
        {
            const auto ed = edge_nodes(k);
            S.Icols(ne + S.p1_of_node[ed[1]], a) -= vz[k];
            S.Icols(ne + S.p1_of_node[ed[0]], a) += vz[k];
        }
    }

    // Faraday along each outside-bounding loop (pushed into the air):
    //   -sum_loop o_e e_e - R_curl.e + i w mu0 (R_sl.g + oint A_s) = 0,  g = -h
    const auto& gg = quad::graded_gauss(5, 6, 0.2);
    const auto pushed = pushed_loops(m, S.coh.generators, cfg.loop_offset); // one mesh conversion
    for (int c = 0; c < G; ++c)
    {
        std::vector<Vec3> pts, dls;
        for (size_t j = 0; j < S.coh.generators.size(); ++j)
        {
            const int coeff = S.loops.outside_bounding[c][j];
            if (!coeff)
            {
                continue;
            }
            const auto& poly = pushed[j];
            for (size_t k = 0; k < poly.size(); ++k)
            {
                const Vec3 a = poly[k], b = poly[(k + 1) % poly.size()];
                // points graded towards both segment ends (the potentials vary on the
                // scale of the offset near the mesh vertices)
                for (int half = 0; half < 2; ++half)
                {
                    for (size_t q = 0; q < gg.size(); ++q)
                    {
                        const double t = half ? 1.0 - 0.5 * gg.x[q] : 0.5 * gg.x[q];
                        const Vec3 x = a + t * (b - a);
                        const Vec3 dl = (0.5 * gg.w[q] * coeff) * (b - a);
                        pts.push_back(x);
                        dls.push_back(dl);
                    }
                }
            }
        }
        const auto F = rwg_line_functionals(*R, pts, dls);
        const cplx iwmu0 = cplx(0, S.w * mu0);
        // e: -o_e on the chain edges and -R_curl
        const Cochain& ch = S.loops.outside_chains[c];
        for (int k = 0; k < R->ndofs; ++k)
        {
            const int e = R->parent_id[k];
            S.Irows(c, pos[k]) += -ch.value[e] - F.curl[k];
            // g = -h_s + D0 psi - sum_a I_a Z_a
            const auto ed = edge_nodes(k);
            S.Irows(c, ne + S.p1_of_node[ed[1]]) += iwmu0 * F.sl[k];
            S.Irows(c, ne + S.p1_of_node[ed[0]]) -= iwmu0 * F.sl[k];
            for (int a = 0; a < G; ++a)
            {
                S.Irows(c, ne + nv + a) -= iwmu0 * F.sl[k] * S.Z[a][pos[k]];
            }
            S.faraday_hs[c][pos[k]] += iwmu0 * F.sl[k];
        }
        S.faraday_pts[c] = std::move(pts);
        S.faraday_dls[c] = std::move(dls);
    }
}

// 4e. orientation of the handle currents and driven rings. loop_axes[a]: the unit vector
//     about which a positive I_a circulates counter-clockwise (from the outside-bounding loop,
//     which runs along the ring). A conductor with `driven` gets its handle current prescribed
//     instead of Faraday's law: the row becomes  I_a = s current, s = sign(loop_axis . axis).
void handle_orientation_and_drive(System& S)
{
    auto& r = S.r;
    const Mesh& m = S.mesh();
    r.loop_axes.assign(S.G, Vec3{});
    r.loop_conductor.assign(S.G, -1);
    std::vector<int> conductor_of_edge(S.topo->edges.size(), -1);
    for (size_t c = 0; c < S.ncond; ++c)
    {
        for (int i = 0; i < r.rwg[c]->ndofs; ++i)
        {
            conductor_of_edge[r.rwg[c]->parent_id[i]] = int(c);
        }
    }
    for (int a = 0; a < S.G; ++a)
    {
        Vec3 area{};
        const auto& ch = S.loops.outside_chains[a].value;
        for (size_t e = 0; e < ch.size(); ++e)
        {
            if (ch[e] != 0)
            {
                const auto& ed = S.topo->edges[e];
                area += (0.5 * ch[e]) * cross(m.nodes[ed[0]], m.nodes[ed[1]]);
                r.loop_conductor[a] = conductor_of_edge[e];
            }
        }
        // a positive I_a flows along the outside-bounding loop (checked against the circuit
        // model of a ring: test eddy3d_loop_current_orientation)
        r.loop_axes[a] = normalized(area);
    }
    for (size_t c = 0; c < S.ncond; ++c)
    {
        const auto& cd = S.cfg.conductors[c];
        if (!cd.driven)
        {
            continue;
        }
        std::vector<int> handles;
        for (int a = 0; a < S.G; ++a)
        {
            if (r.loop_conductor[a] == int(c))
            {
                handles.push_back(a);
            }
        }
        MESH_BEM_CHECK(handles.size() == 1, "a driven conductor must have exactly one hole (genus 1), domain " +
                                                std::to_string(cd.domain) + " has " + std::to_string(handles.size()));
        const int a = handles[0];
        const double sgn = dot(r.loop_axes[a], cd.axis) >= 0 ? 1.0 : -1.0;
        for (int i = 0; i < S.N; ++i)
        {
            S.Irows(a, i) = 0.0;
        }
        S.Irows(a, S.ne + S.nv + a) = 1.0;
        S.driven_handle.push_back(a);
        S.driven_current.push_back(sgn * cd.current);
    }
}

// the right-hand side for source data h_s (edge circulations), q_s (normal components) and the
// source vector potential A (needed for handles); `drive`: include the prescribed handle currents
std::vector<cplx> rhs_for(const System& S, const std::vector<cplx>& hs, const std::vector<cplx>& qs,
                          const FieldFn& A, bool drive)
{
    std::vector<cplx> rhs(S.N, 0.0);
    for (size_t c = 0; c < S.ncond; ++c)
    {
        const int n = S.r.rwg[c]->ndofs, off = S.r.rwg_offset[c];
        S.rhs_e_op[c]->apply(hs.data() + off, rhs.data() + off);
        for (int i = 0; i < n; ++i)
        {
            rhs[off + i] *= S.rhs_e_factor[c];
        }
    }
    std::vector<cplx> tmp(S.nv);
    S.B->apply(qs.data(), tmp.data());
    for (int i = 0; i < S.nv; ++i)
    {
        rhs[S.ne + i] = -tmp[i];
    }
    const cplx iwmu0 = cplx(0, S.w * mu0);
    for (int a = 0; a < S.G; ++a)
    {
        if (std::find(S.driven_handle.begin(), S.driven_handle.end(), a) != S.driven_handle.end())
        {
            continue; // set below
        }
        cplx v = 0;
        for (int k = 0; k < S.ne; ++k)
        {
            v += S.faraday_hs[a][k] * hs[k];
        }
        if (!S.faraday_pts[a].empty())
        {
            MESH_BEM_CHECK(bool(A), "conductors with holes need the vector potential of the source "
                                    "(Eddy3DConfig::source_potential or source_spec)");
            cplx flux = 0;
            for (size_t q = 0; q < S.faraday_pts[a].size(); ++q)
            {
                const CVec3 As = A(S.faraday_pts[a][q]);
                const Vec3& dl = S.faraday_dls[a][q];
                flux += As[0] * dl[0] + As[1] * dl[1] + As[2] * dl[2];
            }
            v -= iwmu0 * flux;
        }
        rhs[S.ne + S.nv + a] = v;
    }
    for (size_t d = 0; d < S.driven_handle.size(); ++d)
    {
        rhs[S.ne + S.nv + S.driven_handle[d]] = drive ? S.driven_current[d] : 0.0;
    }
    return rhs;
}

// 4d. the block system plus the handle current rows / columns as one operator
OpPtr<cplx> full_operator(const System& S)
{
    auto A0 = block_operator<cplx>(S.blocks);
    auto A = std::make_shared<LinearOperator<cplx>>();
    const int N = S.N, G = S.G, nmain = S.ne + S.nv;
    const Matrix<cplx>& Icols = S.Icols;
    const Matrix<cplx>& Irows = S.Irows;
    A->rows = A->cols = N;
    A->apply = [A0, Icols, Irows, nmain, N, G](const cplx* x, cplx* y) {
        A0->apply(x, y);
        for (int i = nmain; i < N; ++i)
        {
            y[i] = 0.0;
        }
        for (int a = 0; a < G; ++a)
        {
            for (int i = 0; i < N; ++i)
            {
                y[i] += Icols(i, a) * x[nmain + a];
            }
        }
        for (int c = 0; c < G; ++c)
        {
            for (int i = 0; i < N; ++i)
            {
                y[nmain + c] += Irows(c, i) * x[i];
            }
        }
    };
    A->near_field = [A0, Icols, Irows, nmain, N, G] {
        SparseEntries<cplx> e = A0->near_field ? A0->near_field() : SparseEntries<cplx>{};
        e.rows = e.cols = N;
        for (int a = 0; a < G; ++a)
        {
            for (int i = 0; i < N; ++i)
            {
                if (Icols(i, a) != 0.0)
                {
                    e.add(i, nmain + a, Icols(i, a));
                }
                if (Irows(a, i) != 0.0)
                {
                    e.add(nmain + a, i, Irows(a, i));
                }
            }
        }
        return e;
    };
    A->dense = [A0, Icols, Irows, nmain, N, G] {
        Matrix<cplx> M(N, N);
        const Matrix<cplx> D = to_dense(*A0);
        for (int j = 0; j < nmain; ++j)
        {
            for (int i = 0; i < nmain; ++i)
            {
                M(i, j) = D(i, j);
            }
        }
        for (int a = 0; a < G; ++a)
        {
            for (int i = 0; i < N; ++i)
            {
                M(i, nmain + a) += Icols(i, a);
            }
        }
        for (int c = 0; c < G; ++c)
        {
            for (int i = 0; i < N; ++i)
            {
                M(nmain + c, i) += Irows(c, i);
            }
        }
        return M;
    };
    return A;
}

// 5a. only impedance conductors, dense: their rows are  M_c e_c + A_c,psi psi + A_c,I I = b_c
//     with the sparse mass matrix M_c, so e is eliminated exactly (Schur complement):
//       e_c = M_c^{-1} (b_c - A_c,psi psi - A_c,I I)
//     and the dense system keeps only psi and the handle currents.
std::vector<cplx> solve_impedance_schur(const System& S, const std::vector<cplx>& rhs)
{
    profile::Scope solve_scope("SIBC: eliminate e + LU");
    const auto& r = S.r;
    const int ne = S.ne, nv = S.nv, G = S.G;
    const int nr = nv + G; // reduced unknowns [psi | I]
    Matrix<cplx> reduced(nr, nr);
    std::vector<cplx> reduced_rhs(nr);
    // e = e0 + E_red [psi; I]
    std::vector<cplx> e0(ne, 0.0);
    Matrix<cplx> e_of(ne, nr);
    for (size_t c = 0; c < S.ncond; ++c)
    {
        const int n = r.rwg[c]->ndofs, off = r.rwg_offset[c];
        const OpPtr<cplx> solve_mass = near_field_preconditioner(*S.blocks[c][c], "lu", 0.0);
        const Matrix<cplx> A_e_psi = to_dense(*S.blocks[c][S.ncond]);
        std::vector<cplx> b(n), sol(n);
        for (int i = 0; i < n; ++i)
        {
            b[i] = rhs[off + i];
        }
        solve_mass->apply(b.data(), sol.data());
        std::copy(sol.begin(), sol.end(), e0.begin() + off);
        for (int j = 0; j < nr; ++j)
        {
            for (int i = 0; i < n; ++i)
            {
                b[i] = j < nv ? -A_e_psi(i, j) : -S.Icols(off + i, j - nv);
            }
            solve_mass->apply(b.data(), sol.data());
            for (int i = 0; i < n; ++i)
            {
                e_of(off + i, j) = sol[i];
            }
        }
    }
    // psi rows: sum_c A_psi,e e + (W + stab) psi + Icols_psi I = rhs_psi
    Matrix<cplx> A_psi_e(nv, ne);
    for (size_t c = 0; c < S.ncond; ++c)
    {
        const Matrix<cplx> part = to_dense(*S.blocks[S.ncond][c]);
        for (int j = 0; j < part.cols; ++j)
        {
            for (int i = 0; i < nv; ++i)
            {
                A_psi_e(i, r.rwg_offset[c] + j) = part(i, j);
            }
        }
    }
    const Matrix<cplx> A_psi_psi = to_dense(*S.blocks[S.ncond][S.ncond]);
    const Matrix<cplx> coupled = matmul(A_psi_e, e_of); // nv x nr
    std::vector<cplx> coupled0(nv);
    gemv(A_psi_e, e0.data(), coupled0.data());
    for (int i = 0; i < nv; ++i)
    {
        for (int j = 0; j < nr; ++j)
        {
            reduced(i, j) = coupled(i, j) + (j < nv ? A_psi_psi(i, j) : S.Icols(ne + i, j - nv));
        }
        reduced_rhs[i] = rhs[ne + i] - coupled0[i];
    }
    // handle rows: Irows_e e + Irows_psi psi + Irows_I I = rhs_I
    for (int a = 0; a < G; ++a)
    {
        cplx constant = 0;
        for (int k = 0; k < ne; ++k)
        {
            constant += S.Irows(a, k) * e0[k];
        }
        for (int j = 0; j < nr; ++j)
        {
            cplx v = S.Irows(a, ne + j);
            for (int k = 0; k < ne; ++k)
            {
                v += S.Irows(a, k) * e_of(k, j);
            }
            reduced(nv + a, j) = v;
        }
        reduced_rhs[nv + a] = rhs[ne + nv + a] - constant;
    }
    const auto lu = lu_factor(std::move(reduced));
    const std::vector<cplx> y = lu.solve(std::span<const cplx>(reduced_rhs));
    std::vector<cplx> x(S.N, 0.0);
    for (int k = 0; k < ne; ++k)
    {
        cplx v = e0[k];
        for (int j = 0; j < nr; ++j)
        {
            v += e_of(k, j) * y[j];
        }
        x[k] = v;
    }
    std::copy(y.begin(), y.end(), x.begin() + ne);
    return x;
}

// 5. solve, for one or several right-hand sides: Schur complement (dense, impedance conductors
//    only), dense LU (factored once), or GMRES with the near-field preconditioner (H-matrices)
std::vector<std::vector<cplx>> solve(System& S, const LinearOperator<cplx>& A, const std::vector<std::vector<cplx>>& rhs)
{
    const auto& cfg = S.cfg;
    std::vector<std::vector<cplx>> x;
    const bool all_impedance = std::all_of(cfg.conductors.begin(), cfg.conductors.end(),
                                           [](const Conductor3D& cd) { return cd.impedance_bc; });
    if (!cfg.solver.hmatrix && all_impedance)
    {
        for (const auto& b : rhs)
        {
            x.push_back(solve_impedance_schur(S, b));
        }
        return x;
    }
    if (!cfg.solver.hmatrix)
    {
        profile::Scope solve_scope("densify + LU");
        const auto lu = lu_factor(to_dense(A));
        for (const auto& b : rhs)
        {
            x.push_back(lu.solve(std::span<const cplx>(b)));
        }
        return x;
    }
    profile::Scope solve_scope("GMRES");
    const OpPtr<cplx> preconditioner =
        near_field_preconditioner(A, cfg.solver.preconditioner, cfg.solver.preconditioner_drop);
    for (const auto& b : rhs)
    {
        std::vector<cplx> xi;
        const auto g = gmres(A, b, xi, cfg.solver.gopt, preconditioner.get());
        S.r.iterations = std::max(S.r.iterations, g.iterations);
        if (cfg.solver.verbose)
        {
            std::printf("  gmres: %d iterations, residual %.2e\n", g.iterations, g.residual);
        }
        x.push_back(std::move(xi));
    }
    return x;
}

// 6a. derived quantities: dn psi (P0), tangential H as edge circulations, losses per conductor
// q = dn psi and the tangential H (edge circulations) of a solution (e, psi, loop_currents)
// for the source data hs, qs
void fill_traces(const System& S, Eddy3DResult& r, const std::vector<cplx>& hs, const std::vector<cplx>& qs)
{
    const Mesh& m = S.mesh();
    r.q = qs;
    r.hs = hs;
    r.h.assign(S.ne, 0.0);
    for (size_t c = 0; c < S.ncond; ++c)
    {
        const auto& R = r.rwg[c];
        const int off = r.rwg_offset[c];
        for (size_t s = 0; s < R->cells.size(); ++s)
        {
            const int cell = R->cells[s];
            const double area = cell_measure(m, cell);
            for (int j = 0; j < R->nlocal(int(s)); ++j)
            {
                if (R->dofs[s][j] >= 0)
                {
                    r.q[cell] += cplx(0, 1.0 / (S.w * mu0)) * R->signs[s][j] / area * r.e[off + R->dofs[s][j]];
                }
            }
        }
        for (int i = 0; i < R->ndofs; ++i)
        {
            const auto& ed = S.topo->edges[R->parent_id[i]];
            r.h[off + i] = hs[off + i] - (r.psi[S.p1_of_node[ed[1]]] - r.psi[S.p1_of_node[ed[0]]]);
            for (int a = 0; a < S.G; ++a)
            {
                r.h[off + i] += r.loop_currents[a] * S.Z[a][off + i];
            }
        }
    }
}

void derived_quantities(System& S)
{
    auto& r = S.r;
    fill_traces(S, r, S.hs, S.qs);
    for (size_t c = 0; c < S.ncond; ++c)
    {
        const auto& R = r.rwg[c];
        const int off = r.rwg_offset[c];
        // losses P = -1/2 Re int e . conj(H_t) = -1/2 Re e^T T conj(g), g = n x H = -h (RWG)
        const auto Tw = mass_matrix(*R, *R, true);
        cplx s = 0;
        for (size_t t = 0; t < Tw.v.size(); ++t)
        {
            s += r.e[off + Tw.r[t]] * Tw.v[t] * std::conj(-r.h[off + Tw.c[t]]);
        }
        ConductorResult3D cr;
        cr.domain = S.cfg.conductors[c].domain;
        cr.name = S.cfg.conductors[c].name;
        cr.power = -0.5 * s.real();
        r.conductors.push_back(cr);
    }
}

// 6b. output fields on the conductor surfaces (cell centers): psi, dn psi, E_t, H_t, J, B.n
void output_fields(System& S)
{
    auto& r = S.r;
    const Mesh& m = S.mesh();
    std::vector<cplx> psin(m.num_nodes(), 0.0);
    for (int i = 0; i < S.nv; ++i)
    {
        psin[r.p1->parent_id[i]] = r.psi[i];
    }
    r.fields.push_back(Field::node("psi", psin));
    std::vector<cplx> Et(3 * m.num_cells(), 0.0), Ht(3 * m.num_cells(), 0.0), J(3 * m.num_cells(), 0.0);
    for (size_t c = 0; c < S.ncond; ++c)
    {
        const auto& R = r.rwg[c];
        const int off = r.rwg_offset[c];
        std::vector<cplx> ec(r.e.begin() + off, r.e.begin() + off + R->ndofs);
        std::vector<cplx> gc(R->ndofs);
        for (int i = 0; i < R->ndofs; ++i)
        {
            gc[i] = -r.h[off + i]; // n x H
        }
        const auto ev = rwg_cell_vectors(*R, ec, m.num_cells());
        const auto gv = rwg_cell_vectors(*R, gc, m.num_cells());
        for (int cell : R->cells)
        {
            const Vec3 nrm = cell_normal(m, cell);
            const CVec3 e3{{ev[3 * cell], ev[3 * cell + 1], ev[3 * cell + 2]}};
            const CVec3 g3{{gv[3 * cell], gv[3 * cell + 1], gv[3 * cell + 2]}};
            const CVec3 et = cross(e3, nrm); // E_t = e x n
            const CVec3 ht = cross(nrm, g3); // H_t = -n x (n x H) ... = (n x H) x n reversed
            for (int d = 0; d < 3; ++d)
            {
                Et[3 * cell + d] = et[d];
                Ht[3 * cell + d] = -ht[d];
                J[3 * cell + d] = S.cfg.conductors[c].sigma * et[d];
            }
        }
    }
    // B.n = mu0 (H_s.n - dn psi): qs holds H_s.n, r.q holds dn psi
    std::vector<cplx> Bn(m.num_cells());
    for (size_t c = 0; c < m.num_cells(); ++c)
    {
        Bn[c] = mu0 * (S.qs[c] - r.q[c]);
    }
    r.fields.push_back(Field::cell("dn_psi", r.q));
    r.fields.push_back(Field::cell("E_tangential", Et, 3));
    r.fields.push_back(Field::cell("H_tangential", Ht, 3));
    r.fields.push_back(Field::cell("J_surface_density", J, 3));
    r.fields.push_back(Field::cell("B_normal", Bn));
}

} // namespace

namespace
{
// line integral of mu0 A along a closed polygon (4 Gauss points per segment)
cplx polygon_flux(const FieldFn& A, const std::vector<Vec3>& pts)
{
    if (!A)
    {
        return 0.0;
    }
    const auto& g = quad::gauss_legendre(4);
    cplx f = 0;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        const Vec3 a = pts[i], b = pts[(i + 1) % pts.size()];
        for (size_t q = 0; q < g.size(); ++q)
        {
            const CVec3 As = A(a + g.x[q] * (b - a));
            f += g.w[q] * mu0 * (As[0] * (b[0] - a[0]) + As[1] * (b[1] - a[1]) + As[2] * (b[2] - a[2]));
        }
    }
    return f;
}

// the source split for superposition: the prescribed part, and one unit-current source per
// voltage-driven wire
struct SourcePart
{
    FieldFn H, A;
};
} // namespace

Eddy3DResult solve_eddy3d(const Mesh& in, const Eddy3DConfig& cfg)
{
    MESH_BEM_CHECK(in.dim == 3, "solve_eddy3d needs a 3D surface mesh");
    if (!cfg.source && !cfg.source_spec.empty())
    {
        Eddy3DConfig with_source = cfg;
        with_source.source = cfg.source_spec.field();
        with_source.source_potential = cfg.source_spec.potential();
        return solve_eddy3d(in, with_source);
    }
    profile::Scope scope("eddy3d");
    const bool any_driven =
        std::any_of(cfg.conductors.begin(), cfg.conductors.end(), [](const Conductor3D& c) { return c.driven; });
    MESH_BEM_CHECK(bool(cfg.source) || any_driven, "solve_eddy3d needs a source field or a driven conductor");
    Eddy3DResult r;
    r.omega = 2 * pi * cfg.frequency;
    System S{.cfg = cfg, .r = r};
    S.w = r.omega;

    // sources: with voltage-driven wires the source is taken from source_spec, split into the
    // prescribed part and one unit current per voltage-driven wire
    const auto& wires = cfg.source_spec.wires;
    std::vector<size_t> vdriven;
    for (size_t i = 0; i < wires.size(); ++i)
    {
        if (wires[i].voltage_driven)
        {
            vdriven.push_back(i);
        }
    }
    SourceSpec external = cfg.source_spec; // uniform field and circular coils
    external.wires.clear();
    std::vector<SourcePart> parts;
    if (vdriven.empty())
    {
        parts.push_back({cfg.source, cfg.source_potential});
    }
    else
    {
        SourceSpec fixed = cfg.source_spec;
        std::erase_if(fixed.wires, [](const WireSpec& w) { return w.voltage_driven; });
        parts.push_back({fixed.field(), fixed.potential()});
        for (size_t v : vdriven)
        {
            parts.push_back({polygon_coil_field(wires[v].points, 1.0), polygon_coil_potential(wires[v].points, 1.0)});
        }
    }
    const FieldFn zero_field = [](const Vec3&) { return CVec3{}; };

    setup_surfaces(S, in);
    handle_fields(S);
    assemble_laplace(S);
    for (size_t c = 0; c < S.ncond; ++c)
    {
        assemble_conductor(S, c);
    }
    assemble_handles(S);
    handle_orientation_and_drive(S);
    const OpPtr<cplx> A = full_operator(S);
    std::vector<std::vector<cplx>> hs(parts.size()), qs(parts.size()), rhs;
    for (size_t k = 0; k < parts.size(); ++k)
    {
        source_data(S, parts[k].H ? parts[k].H : zero_field, hs[k], qs[k]);
        rhs.push_back(rhs_for(S, hs[k], qs[k], parts[k].A, /*drive=*/k == 0));
    }
    r.assembly_seconds = seconds_since(S.t0);

    const auto t1 = clock::now();
    const auto xs = solve(S, *A, rhs);
    r.solve_seconds = seconds_since(t1);
    auto unpack = [&](const std::vector<cplx>& x, Eddy3DResult& out) {
        out.e.assign(x.begin(), x.begin() + S.ne);
        out.psi.assign(x.begin() + S.ne, x.begin() + S.ne + S.nv);
        out.loop_currents.assign(x.begin() + S.ne + S.nv, x.end());
    };

    // wires: inductances, the reaction flux through each wire, the circuit equations of the
    // voltage-driven ones:  V_v = R_v I_v + i w (F_v0 + sum_w F_vw I_w)
    const auto L = wire_inductance(wires);
    const FieldFn A_external = external.potential();
    Eddy3DConfig no_source = cfg; // reaction part of the receiver coil flux
    no_source.source_potential = nullptr;
    auto reaction_flux = [&](const Eddy3DResult& res, size_t v) {
        return eddy3d_coil(res, no_source, wires[v].points).flux_reaction;
    };
    std::vector<cplx> current(wires.size());
    for (size_t i = 0; i < wires.size(); ++i)
    {
        current[i] = wires[i].current;
    }
    std::vector<cplx> x = xs[0];
    std::vector<cplx> hs_total = hs[0], qs_total = qs[0];
    if (!vdriven.empty())
    {
        const size_t nvd = vdriven.size();
        std::vector<Eddy3DResult> comp(parts.size(), r);
        for (size_t k = 0; k < parts.size(); ++k)
        {
            unpack(xs[k], comp[k]);
            fill_traces(S, comp[k], hs[k], qs[k]);
        }
        Matrix<cplx> Z(static_cast<int>(nvd), static_cast<int>(nvd));
        std::vector<cplx> b(nvd);
        for (size_t i = 0; i < nvd; ++i)
        {
            const size_t v = vdriven[i];
            cplx F0 = polygon_flux(A_external, wires[v].points) + reaction_flux(comp[0], v);
            for (size_t w = 0; w < wires.size(); ++w)
            {
                if (!wires[w].voltage_driven)
                {
                    F0 += L[v][w] * wires[w].current;
                }
            }
            b[i] = wires[v].voltage - cplx(0, S.w) * F0;
            for (size_t j = 0; j < nvd; ++j)
            {
                const cplx F = L[v][vdriven[j]] + reaction_flux(comp[j + 1], v);
                Z(int(i), int(j)) = cplx(0, S.w) * F + (i == j ? wires[v].resistance : 0.0);
            }
        }
        const auto I = lu_factor(std::move(Z)).solve(std::span<const cplx>(b));
        for (size_t j = 0; j < nvd; ++j)
        {
            current[vdriven[j]] = I[j];
            for (size_t i = 0; i < x.size(); ++i)
            {
                x[i] += I[j] * xs[j + 1][i];
            }
            for (size_t i = 0; i < hs_total.size(); ++i)
            {
                hs_total[i] += I[j] * hs[j + 1][i];
            }
            for (size_t i = 0; i < qs_total.size(); ++i)
            {
                qs_total[i] += I[j] * qs[j + 1][i];
            }
        }
    }
    unpack(x, r);
    S.hs = std::move(hs_total);
    S.qs = std::move(qs_total);
    derived_quantities(S);
    output_fields(S);
    // terminal quantities of all wires (prescribed current or voltage)
    for (size_t v = 0; v < wires.size(); ++v)
    {
        WireResult3D wr;
        wr.name = wires[v].name;
        wr.current = current[v];
        wr.flux = polygon_flux(A_external, wires[v].points) + reaction_flux(r, v);
        for (size_t w = 0; w < wires.size(); ++w)
        {
            wr.flux += L[v][w] * current[w];
        }
        wr.voltage = wires[v].resistance * current[v] + cplx(0, S.w) * wr.flux;
        r.wires.push_back(wr);
    }
    return r;
}

Eddy3DConfig with_solved_wire_currents(Eddy3DConfig cfg, const Eddy3DResult& r)
{
    for (size_t i = 0; i < cfg.source_spec.wires.size() && i < r.wires.size(); ++i)
    {
        cfg.source_spec.wires[i].current = r.wires[i].current;
    }
    if (!cfg.source_spec.empty())
    {
        cfg.source = cfg.source_spec.field();
        cfg.source_potential = cfg.source_spec.potential();
    }
    return cfg;
}

} // namespace mesh_tools::bem

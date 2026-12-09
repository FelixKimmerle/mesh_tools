#include "eddy3d.hpp"

#include <mesh_bem/assembly/basis.hpp>
#include <mesh_bem/assembly/fast_potential.hpp>
#include <mesh_bem/assembly/potential.hpp>
#include <mesh_bem/core/profile.hpp>
#include <mesh_bem/kernel/kernels.hpp>
#include <mesh_bem/quadrature/rules.hpp>
#include <mesh_bem/topology/cohomology.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <map>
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

OpPtr<cplx> sparse_op(int m, int n, const std::vector<int>& r, const std::vector<int>& c, const std::vector<cplx>& v)
{
    return sparse_operator<cplx>(
        std::make_shared<SparseMatrix<cplx>>(SparseMatrix<cplx>::from_triplets(m, n, r, c, v)));
}

OpPtr<cplx> sparse_op(const Triplets& t, bool transpose = false)
{
    std::vector<cplx> v(t.v.begin(), t.v.end());
    auto A = std::make_shared<SparseMatrix<cplx>>(SparseMatrix<cplx>::from_triplets(t.rows, t.cols, t.r, t.c, v));
    return sparse_operator<cplx>(A, transpose);
}

// Surface curls of the P1 hat functions on a flat triangle with corners p_0, p_1, p_2:
//     curl_G phi_i = n x grad_G phi_i = (p_{i+2} - p_{i+1}) / (2 |T|)
// (constant on the cell; the sum over i vanishes, as the curl of a constant must).
// C_d (cells x nodes) holds the component d, weighted with nothing: V0 integrates
// indicator functions, so <curl phi_i, V curl phi_j> = sum_d (C_d^T V0 C_d)_ij.
OpPtr<cplx> laplace_hypersingular_from_single_layer(const Mesh& m, const Space& p0, const std::vector<int>& p1_of_node,
                                                    OpPtr<cplx> V0)
{
    const int num_nodes_p1 = *std::max_element(p1_of_node.begin(), p1_of_node.end()) + 1;
    std::vector<std::shared_ptr<SparseMatrix<cplx>>> curl(3);
    for (int d = 0; d < 3; ++d)
    {
        std::vector<int> rows, cols;
        std::vector<cplx> values;
        for (int slot = 0; slot < int(p0.cells.size()); ++slot)
        {
            const auto& v = m.cells[p0.cells[slot]];
            const Vec3 p[3] = {m.nodes[v[0]], m.nodes[v[1]], m.nodes[v[2]]};
            const double twice_area = norm(cross(p[1] - p[0], p[2] - p[0]));
            for (int i = 0; i < 3; ++i)
            {
                const Vec3 opposite_edge = p[(i + 2) % 3] - p[(i + 1) % 3];
                rows.push_back(p0.dofs[slot][0]);
                cols.push_back(p1_of_node[v[i]]);
                values.push_back(opposite_edge[d] / twice_area);
            }
        }
        curl[d] = std::make_shared<SparseMatrix<cplx>>(
            SparseMatrix<cplx>::from_triplets(p0.ndofs, num_nodes_p1, rows, cols, values));
    }
    std::vector<std::pair<cplx, OpPtr<cplx>>> terms;
    for (int d = 0; d < 3; ++d)
    {
        const OpPtr<cplx> C = sparse_operator<cplx>(curl[d]), CT = sparse_operator<cplx>(curl[d], /*transpose=*/true);
        terms.push_back({1.0, product<cplx>(CT, product<cplx>(V0, C))});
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
    const auto t0 = clock::now();
    MESH_BEM_CHECK(bool(cfg.source), "solve_eddy3d needs a source field");
    Eddy3DResult r;
    r.omega = 2 * pi * cfg.frequency;
    const double w = r.omega;

    // 1. the conductor surfaces, oriented into the air, as one mesh (same node numbers)
    auto surf = std::make_shared<Mesh>();
    surf->dim = 3;
    surf->nodes = in.nodes;
    std::vector<std::vector<int>> cells_of(cfg.conductors.size());
    for (size_t c = 0; c < cfg.conductors.size(); ++c)
    {
        const DomainBoundary b = domain_boundary(in, cfg.conductors[c].domain);
        MESH_BEM_CHECK(!b.cell_ids.empty(), "conductor domain without boundary cells");
        for (size_t k = 0; k < b.mesh->num_cells(); ++k)
        {
            MESH_BEM_CHECK(b.mesh->dom_plus[k] == cfg.air_domain,
                        "every conductor must be surrounded by air (touching conductors are not supported yet)");
            cells_of[c].push_back(int(surf->num_cells()));
            surf->add_cell(b.mesh->types[k], b.mesh->cells[k], cfg.conductors[c].domain, cfg.air_domain);
        }
    }
    r.surface = surf;
    const Mesh& m = *surf;
    auto topo = std::make_shared<Topology>(build_topology(m));
    MESH_BEM_CHECK(topo->boundary_edges.empty(), "conductor surfaces must be closed");
    r.p1 = make_space(surf, SpaceKind::P1, {}, topo);
    r.p0 = make_space(surf, SpaceKind::P0, {}, topo);
    const int nv = r.p1->ndofs, nc = r.p0->ndofs;
    std::vector<int> p1_of_node(m.num_nodes(), -1);
    for (int i = 0; i < nv; ++i)
    {
        p1_of_node[r.p1->parent_id[i]] = i;
    }

    const size_t ncond = cfg.conductors.size();
    int ne = 0;
    for (size_t c = 0; c < ncond; ++c)
    {
        r.rwg.push_back(make_space(surf, SpaceKind::RWG, cells_of[c], topo));
        r.rwg_offset.push_back(ne);
        ne += r.rwg.back()->ndofs;
    }

    // 2. source data: edge circulations h_s (per RWG dof) and normal component q_s (P0)
    const auto& g1 = quad::gauss_legendre(4);
    std::vector<cplx> hs(ne, 0.0);
    for (size_t c = 0; c < ncond; ++c)
    {
        for (int i = 0; i < r.rwg[c]->ndofs; ++i)
        {
            const auto& ed = topo->edges[r.rwg[c]->parent_id[i]];
            const Vec3 a = m.nodes[ed[0]], b = m.nodes[ed[1]];
            cplx s = 0;
            for (size_t k = 0; k < g1.size(); ++k)
            {
                const CVec3 H = cfg.source(a + g1.x[k] * (b - a));
                s += g1.w[k] * (H[0] * (b[0] - a[0]) + H[1] * (b[1] - a[1]) + H[2] * (b[2] - a[2]));
            }
            hs[r.rwg_offset[c] + i] = s;
        }
    }
    std::vector<cplx> qs(nc, 0.0);
    {
        const auto& tri = quad::triangle(6);
        const auto& sq = quad::square(4);
        for (size_t c = 0; c < m.num_cells(); ++c)
        {
            cplx s = 0;
            double area = 0;
            auto add = [&](const PointGeo& p, double wq) {
                const CVec3 H = cfg.source(p.x);
                s += wq * p.J * (H[0] * p.n[0] + H[1] * p.n[1] + H[2] * p.n[2]);
                area += wq * p.J;
            };
            if (m.types[c] == CellType::Tri3)
            {
                const auto g = cell_geo<Tri3>(m, c);
                for (size_t k = 0; k < tri.size(); ++k)
                {
                    add(g.eval(tri.x[k]), tri.w[k]);
                }
            }
            else
            {
                const auto g = cell_geo<Quad4>(m, c);
                for (size_t k = 0; k < sq.size(); ++k)
                {
                    add(g.eval(sq.x[k]), sq.w[k]);
                }
            }
            qs[c] = s / area; // cell mean (P0 coefficient of the L2 projection)
        }
    }

    // 2b. topology: handles of the conductors (cohomology of the surfaces)
    const SurfaceCohomology coh = [&] {
        profile::Scope s("cohomology");
        return surface_cohomology(m, *topo);
    }();
    const int G = coh.genus;
    r.genus = G;
    MESH_BEM_CHECK(G == 0 || bool(cfg.source_potential),
                "conductors with holes need Eddy3DConfig::source_potential (vector potential of the source)");
    // cohomology fields restricted to the RWG dofs (per conductor, concatenated)
    std::vector<std::vector<cplx>> Z(G, std::vector<cplx>(ne, 0.0));
    for (int a = 0; a < G; ++a)
    {
        for (size_t c = 0; c < ncond; ++c)
        {
            for (int i = 0; i < r.rwg[c]->ndofs; ++i)
            {
                Z[a][r.rwg_offset[c] + i] = coh.current_fields[a].value[r.rwg[c]->parent_id[i]];
            }
        }
    }

    // 3. operators.  Unknowns: [e_1 ... e_C | psi | I_1 ... I_G]
    const int N = ne + nv + G;
    r.unknowns = N;
    std::vector<std::vector<OpPtr<cplx>>> blocks(ncond + 1, std::vector<OpPtr<cplx>>(ncond + 1));
    std::vector<cplx> rhs(N, 0.0);
    // dense couplings of the handle currents: columns (N x G) and rows (G x N)
    Matrix<cplx> Icols(N, G), Irows(G, N);

    // Laplace part (all conductor surfaces together)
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
        W = laplace_hypersingular_from_single_layer(m, *r.p0, p1_of_node, V0);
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
    OpPtr<cplx> B;
    {
        Triplets M10 = M01; // the transposed mass matrix
        std::swap(M10.rows, M10.cols);
        std::swap(M10.r, M10.c);
        if (cfg.solver.hmatrix)
        {
            B = sum<cplx>({{0.5, sparse_op(M10)}, {1.0, hmatrix_transpose_operator<cplx>(K_hmatrix)}});
        }
        else
        {
            auto KM = sum<cplx>({{0.5, sparse_op(M01)}, {1.0, K}});
            B = dense_operator<cplx>(std::make_shared<Matrix<cplx>>(transpose(to_dense(*KM))));
        }
    }
    // W + alpha m m^T: removes the constant null space of psi (rows sum to zero anyway)
    std::vector<cplx> mvec(nv, 0.0);
    for (size_t t = 0; t < M01.v.size(); ++t)
    {
        mvec[M01.c[t]] += M01.v[t];
    }
    {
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
        stab->dense = [mvec, alpha, nv] {
            Matrix<cplx> S(nv, nv);
            for (int j = 0; j < nv; ++j)
            {
                for (int i = 0; i < nv; ++i)
                {
                    S(i, j) = alpha * mvec[i] * mvec[j];
                }
            }
            return S;
        };
        stab->apply = [mvec, alpha, nv](const cplx* x, cplx* y) {
            cplx s = 0;
            for (int i = 0; i < nv; ++i)
            {
                s += mvec[i] * x[i];
            }
            for (int i = 0; i < nv; ++i)
            {
                y[i] = alpha * mvec[i] * s;
            }
        };
        blocks[ncond][ncond] = sum<cplx>({{1.0, W}, {1.0, stab}});
    }
    {
        std::vector<cplx> tmp(nv);
        B->apply(qs.data(), tmp.data());
        for (int i = 0; i < nv; ++i)
        {
            rhs[ne + i] = -tmp[i];
        }
    }

    for (size_t c = 0; c < ncond; ++c)
    {
        const auto& cd = cfg.conductors[c];
        const double mu = mu0 * cd.mu_r;
        const cplx k = wavenumber_from_k2(cplx(0, -w * mu * cd.sigma));
        const auto& R = r.rwg[c];
        const int n = R->ndofs, off = r.rwg_offset[c];
        // D0: P1 -> RWG edges (n0 < n1): +1 at n1, -1 at n0
        std::vector<int> dr, dc;
        std::vector<cplx> dv;
        for (int i = 0; i < n; ++i)
        {
            const auto& ed = topo->edges[R->parent_id[i]];
            dr.push_back(i), dc.push_back(p1_of_node[ed[1]]), dv.push_back(1.0);
            dr.push_back(i), dc.push_back(p1_of_node[ed[0]]), dv.push_back(-1.0);
        }
        auto D0 = sparse_op(n, nv, dr, dc, dv);
        auto Tw = sparse_op(mass_matrix(*R, *R, /*twisted=*/true));
        std::vector<cplx> hsc(hs.begin() + off, hs.begin() + off + n), tmp(n);
        if (cd.impedance_bc)
        {
            // Surface impedance (Leontovich) condition E_t = Z_s n x H, Z_s = sqrt(i w mu / sigma):
            // e = n x E = -Z_s H_t. With H_t = sum_j h_j w_j (Whitney edge functions
            // w_j = n x f_j) its Galerkin projection onto RWG is  M e = Z_s T h  (M: RWG mass
            // matrix, T: twisted mass), h = h_s - D0 psi + sum_a I_a Z_a. Sparse, local: the
            // conductor's Maxwell operators are not needed.
            const cplx Zs = std::sqrt(cplx(0, w * mu / cd.sigma));
            blocks[c][c] = sparse_op(mass_matrix(*R, *R));
            blocks[c][ncond] = sum<cplx>({{Zs, product<cplx>(Tw, D0)}});
            Tw->apply(hsc.data(), tmp.data());
            for (int i = 0; i < n; ++i)
            {
                rhs[off + i] = Zs * tmp[i];
            }
            for (int a = 0; a < G; ++a)
            {
                std::vector<cplx> za(Z[a].begin() + off, Z[a].begin() + off + n);
                Tw->apply(za.data(), tmp.data());
                for (int i = 0; i < n; ++i)
                {
                    Icols(off + i, a) -= Zs * tmp[i];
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
            blocks[c][c] = E;
            blocks[c][ncond] = sum<cplx>({{-iwmu, product<cplx>(Ac, D0)}});
            Ac->apply(hsc.data(), tmp.data());
            for (int i = 0; i < n; ++i)
            {
                rhs[off + i] = -iwmu * tmp[i];
            }
            // handle currents: j contains i w mu I_a Z_a
            for (int a = 0; a < G; ++a)
            {
                std::vector<cplx> za(Z[a].begin() + off, Z[a].begin() + off + n);
                Ac->apply(za.data(), tmp.data());
                for (int i = 0; i < n; ++i)
                {
                    Icols(off + i, a) += iwmu * tmp[i];
                }
            }
        }
        // Dv: RWG -> P0, surface divergence (sign / area per cell)
        std::vector<int> vr, vc;
        std::vector<cplx> vv;
        for (size_t s = 0; s < R->cells.size(); ++s)
        {
            const int cell = R->cells[s];
            const double area = cell_measure(m, cell);
            for (int j = 0; j < R->nlocal(int(s)); ++j)
            {
                if (R->dofs[s][j] >= 0)
                {
                    vr.push_back(cell), vc.push_back(R->dofs[s][j]), vv.push_back(R->signs[s][j] / area);
                }
            }
        }
        auto Dv = sparse_op(nc, n, vr, vc, vv);
        blocks[ncond][c] = sum<cplx>({{cplx(0, 1.0 / (w * mu0)), product<cplx>(B, Dv)}});
        if (cfg.solver.verbose)
        {
            std::printf("  conductor %d: %d RWG dofs, %.2fs\n", cd.domain, n, seconds_since(t0));
        }
    }
    if (G > 0)
    {
        // all RWG dofs of all conductors in one space (for the Laplace vector potentials)
        std::vector<int> all_cells;
        for (const auto& cl : cells_of)
        {
            all_cells.insert(all_cells.end(), cl.begin(), cl.end());
        }
        auto R = make_space(surf, SpaceKind::RWG, all_cells, topo);
        // map: dof of R -> position in the concatenated e / h vectors (via the edge id)
        std::vector<int> pos_of_edge(topo->edges.size(), -1);
        for (size_t c = 0; c < ncond; ++c)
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
        auto edge_nodes = [&](int k) { return topo->edges[R->parent_id[k]]; };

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
                if (Z[a][pos[k]] != 0.0)
                {
                    support.push_back(k), zs.push_back(Z[a][pos[k]]);
                }
            }
            Matrix<cplx> blk(R->ndofs, int(support.size()));
            Vvec->block(all, support, blk.data.data());
            std::vector<cplx> vz(R->ndofs, 0.0);
            gemv(blk, zs.data(), vz.data());
            for (int k = 0; k < R->ndofs; ++k)
            {
                const auto ed = edge_nodes(k);
                Icols(ne + p1_of_node[ed[1]], a) -= vz[k];
                Icols(ne + p1_of_node[ed[0]], a) += vz[k];
            }
        }

        // Faraday along each outside-bounding loop (pushed into the air):
        //   -sum_loop o_e e_e - R_curl.e + i w mu0 (R_sl.g + oint A_s) = 0,  g = -h
        const auto& g1 = quad::gauss_legendre(6);
        for (int c = 0; c < G; ++c)
        {
            const int row = ne + nv + c;
            std::vector<Vec3> pts, dls;
            cplx flux_s = 0;
            for (size_t j = 0; j < coh.generators.size(); ++j)
            {
                const int coeff = coh.outside_bounding[c][j];
                if (!coeff)
                {
                    continue;
                }
                const auto poly = pushed_loop(m, *topo, coh.generators[j], cfg.loop_offset);
                for (size_t k = 0; k < poly.size(); ++k)
                {
                    const Vec3 a = poly[k], b = poly[(k + 1) % poly.size()];
                    // points graded towards both segment ends (the potentials vary on the
                    // scale of the offset near the mesh vertices)
                    for (int half = 0; half < 2; ++half)
                    {
                        const auto& gg = quad::graded_gauss(5, 6, 0.2);
                        for (size_t q = 0; q < gg.size(); ++q)
                        {
                            const double t = half ? 1.0 - 0.5 * gg.x[q] : 0.5 * gg.x[q];
                            const Vec3 x = a + t * (b - a);
                            const Vec3 dl = (0.5 * gg.w[q] * coeff) * (b - a);
                            pts.push_back(x);
                            dls.push_back(dl);
                            const CVec3 As = cfg.source_potential(x);
                            flux_s += As[0] * dl[0] + As[1] * dl[1] + As[2] * dl[2];
                        }
                    }
                }
                (void)g1;
            }
            const auto F = rwg_line_functionals(*R, pts, dls);
            const cplx iwmu0 = cplx(0, w * mu0);
            // e: -o_e on the chain edges and -R_curl
            const Cochain& ch = coh.outside_chains[c];
            for (int k = 0; k < R->ndofs; ++k)
            {
                const int e = R->parent_id[k];
                Irows(c, pos[k]) += -ch.value[e] - F.curl[k];
                // g = -h_s + D0 psi - sum_a I_a Z_a
                const auto ed = edge_nodes(k);
                Irows(c, ne + p1_of_node[ed[1]]) += iwmu0 * F.sl[k];
                Irows(c, ne + p1_of_node[ed[0]]) -= iwmu0 * F.sl[k];
                for (int a = 0; a < G; ++a)
                {
                    Irows(c, ne + nv + a) -= iwmu0 * F.sl[k] * Z[a][pos[k]];
                }
                rhs[row] += iwmu0 * F.sl[k] * hs[pos[k]];
            }
            rhs[row] -= iwmu0 * flux_s;
        }
    }

    auto A0 = block_operator<cplx>(blocks);
    // add the handle current rows / columns around the main block system
    auto A = std::make_shared<LinearOperator<cplx>>();
    A->rows = A->cols = N;
    const int nmain = ne + nv;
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
    r.assembly_seconds = seconds_since(t0);

    // 4. solve
    const auto t1 = clock::now();
    std::vector<cplx> x;
    bool all_impedance = true;
    for (const auto& cd : cfg.conductors)
    {
        all_impedance = all_impedance && cd.impedance_bc;
    }
    if (!cfg.solver.hmatrix && all_impedance)
    {
        // Only impedance conductors: their rows are  M_c e_c + A_c,psi psi + A_c,I I = b_c
        // with the sparse mass matrix M_c, so e is eliminated exactly (Schur complement):
        //   e_c = M_c^{-1} (b_c - A_c,psi psi - A_c,I I)
        // and the dense system keeps only psi and the handle currents.
        profile::Scope solve_scope("SIBC: eliminate e + LU");
        const int nr = nv + G; // reduced unknowns [psi | I]
        Matrix<cplx> reduced(nr, nr);
        std::vector<cplx> reduced_rhs(nr);
        // e = e0 + E_red [psi; I]
        std::vector<cplx> e0(ne, 0.0);
        Matrix<cplx> e_of(ne, nr);
        for (size_t c = 0; c < ncond; ++c)
        {
            const int n = r.rwg[c]->ndofs, off = r.rwg_offset[c];
            const OpPtr<cplx> solve_mass = near_field_preconditioner(*blocks[c][c], "lu", 0.0);
            const Matrix<cplx> A_e_psi = to_dense(*blocks[c][ncond]);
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
                    b[i] = j < nv ? -A_e_psi(i, j) : -Icols(off + i, j - nv);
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
        for (size_t c = 0; c < ncond; ++c)
        {
            const Matrix<cplx> part = to_dense(*blocks[ncond][c]);
            for (int j = 0; j < part.cols; ++j)
            {
                for (int i = 0; i < nv; ++i)
                {
                    A_psi_e(i, r.rwg_offset[c] + j) = part(i, j);
                }
            }
        }
        const Matrix<cplx> A_psi_psi = to_dense(*blocks[ncond][ncond]);
        const Matrix<cplx> coupled = matmul(A_psi_e, e_of); // nv x nr
        std::vector<cplx> coupled0(nv);
        gemv(A_psi_e, e0.data(), coupled0.data());
        for (int i = 0; i < nv; ++i)
        {
            for (int j = 0; j < nr; ++j)
            {
                reduced(i, j) = coupled(i, j) + (j < nv ? A_psi_psi(i, j) : Icols(ne + i, j - nv));
            }
            reduced_rhs[i] = rhs[ne + i] - coupled0[i];
        }
        // handle rows: Irows_e e + Irows_psi psi + Irows_I I = rhs_I
        for (int a = 0; a < G; ++a)
        {
            cplx constant = 0;
            for (int k = 0; k < ne; ++k)
            {
                constant += Irows(a, k) * e0[k];
            }
            for (int j = 0; j < nr; ++j)
            {
                cplx v = Irows(a, ne + j);
                for (int k = 0; k < ne; ++k)
                {
                    v += Irows(a, k) * e_of(k, j);
                }
                reduced(nv + a, j) = v;
            }
            reduced_rhs[nv + a] = rhs[ne + nv + a] - constant;
        }
        const auto lu = lu_factor(std::move(reduced));
        const std::vector<cplx> y = lu.solve(std::span<const cplx>(reduced_rhs));
        x.assign(N, 0.0);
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
    }
    else if (!cfg.solver.hmatrix)
    {
        profile::Scope solve_scope("densify + LU");
        const auto lu = lu_factor(to_dense(*A));
        x = lu.solve(std::span<const cplx>(rhs));
    }
    else
    {
        profile::Scope solve_scope("GMRES");
        const OpPtr<cplx> preconditioner =
            near_field_preconditioner(*A, cfg.solver.preconditioner, cfg.solver.preconditioner_drop);
        const auto g = gmres(*A, rhs, x, cfg.solver.gopt, preconditioner.get());
        r.iterations = g.iterations;
        if (cfg.solver.verbose)
        {
            std::printf("  gmres: %d iterations, residual %.2e\n", g.iterations, g.residual);
        }
    }
    r.solve_seconds = seconds_since(t1);
    r.e.assign(x.begin(), x.begin() + ne);
    r.psi.assign(x.begin() + ne, x.begin() + ne + nv);
    r.loop_currents.assign(x.begin() + ne + nv, x.end());

    // 5. derived quantities
    r.q = qs;
    r.hs = hs;
    r.h.assign(ne, 0.0);
    for (size_t c = 0; c < ncond; ++c)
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
                    r.q[cell] += cplx(0, 1.0 / (w * mu0)) * R->signs[s][j] / area * r.e[off + R->dofs[s][j]];
                }
            }
        }
        for (int i = 0; i < R->ndofs; ++i)
        {
            const auto& ed = topo->edges[R->parent_id[i]];
            r.h[off + i] = hs[off + i] - (r.psi[p1_of_node[ed[1]]] - r.psi[p1_of_node[ed[0]]]);
            for (int a = 0; a < G; ++a)
            {
                r.h[off + i] += r.loop_currents[a] * Z[a][off + i];
            }
        }
        // losses P = -1/2 Re int e . conj(H_t) = -1/2 Re e^T T conj(g), g = n x H = -h (RWG)
        const auto Tw = mass_matrix(*R, *R, true);
        cplx s = 0;
        for (size_t t = 0; t < Tw.v.size(); ++t)
        {
            s += r.e[off + Tw.r[t]] * Tw.v[t] * std::conj(-r.h[off + Tw.c[t]]);
        }
        ConductorResult3D cr;
        cr.domain = cfg.conductors[c].domain;
        cr.name = cfg.conductors[c].name;
        cr.power = -0.5 * s.real();
        r.conductors.push_back(cr);
    }

    // 6. output fields on the conductor surfaces
    {
        std::vector<cplx> psin(m.num_nodes(), 0.0);
        for (int i = 0; i < nv; ++i)
        {
            psin[r.p1->parent_id[i]] = r.psi[i];
        }
        r.fields.push_back(Field::node("psi", psin));
        std::vector<cplx> Et(3 * m.num_cells(), 0.0), Ht(3 * m.num_cells(), 0.0), J(3 * m.num_cells(), 0.0);
        std::vector<cplx> Bn(m.num_cells());
        for (size_t c = 0; c < ncond; ++c)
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
                    J[3 * cell + d] = cfg.conductors[c].sigma * et[d];
                }
            }
        }
        for (size_t c = 0; c < m.num_cells(); ++c)
        {
            Bn[c] = mu0 * (qs[c] - r.q[c]) + mu0 * 0.0;
        }
        // B.n = mu0 (H_s.n - dn psi): qs holds H_s.n, r.q holds dn psi
        for (size_t c = 0; c < m.num_cells(); ++c)
        {
            Bn[c] = mu0 * (qs[c] - r.q[c]);
        }
        r.fields.push_back(Field::cell("dn_psi", r.q));
        r.fields.push_back(Field::cell("E_tangential", Et, 3));
        r.fields.push_back(Field::cell("H_tangential", Ht, 3));
        r.fields.push_back(Field::cell("J_surface_density", J, 3));
        r.fields.push_back(Field::cell("B_normal", Bn));
    }
    return r;
}

namespace
{
// winding number of the closed surface of `domain` around x (1 inside, 0 outside), by the
// solid angles of the cells (Van Oosterom & Strackee 1983); quads as two triangles
// winding number of the closed surface `boundary` (cells and orientation signs, see
// Mesh::boundary_of) around x: 1 inside, 0 outside (sum of signed solid angles / 4 pi)
double winding_number(const Mesh& m, const std::vector<std::pair<int, int>>& boundary, const Vec3& x)
{
    double total = 0;
    auto triangle = [&](const Vec3& p0, const Vec3& p1, const Vec3& p2) {
        const Vec3 a = p0 - x, b = p1 - x, c = p2 - x;
        const double la = norm(a), lb = norm(b), lc = norm(c);
        const double numerator = dot(a, cross(b, c));
        const double denominator = la * lb * lc + dot(a, b) * lc + dot(a, c) * lb + dot(b, c) * la;
        total += 2 * std::atan2(numerator, denominator);
    };
    for (auto [cell, sign] : boundary)
    {
        const auto& v = m.cells[cell];
        const double before = total;
        triangle(m.nodes[v[0]], m.nodes[v[1]], m.nodes[v[2]]);
        if (m.types[cell] == CellType::Quad4)
        {
            triangle(m.nodes[v[0]], m.nodes[v[2]], m.nodes[v[3]]);
        }
        if (sign < 0)
        {
            total = before - (total - before);
        }
    }
    return total / (4 * pi);
}

void add_into(std::vector<CVec3>& acc, const std::vector<CVec3>& v, cplx factor)
{
    for (size_t i = 0; i < acc.size(); ++i)
    {
        for (int d = 0; d < 3; ++d)
        {
            acc[i][d] += factor * v[i][d];
        }
    }
}

// the air-side potentials: H_r and A_r at points
void air_fields(const Eddy3DResult& r, const std::vector<Vec3>& pts, std::vector<CVec3>& Hr, std::vector<CVec3>& Ar)
{
    Hr.assign(pts.size(), CVec3{});
    Ar.assign(pts.size(), CVec3{});
    if (pts.empty())
    {
        return;
    }
    const double w = r.omega;
    // all Laplace potentials of the air in one fast evaluation:
    //   H_r = curl S(n x H_r) - grad S(n . H_r)
    //   A   = mu0 S(n x H) + (i / w) curl S(e)        (e = n x E on the conductor side)
    using K = FieldPotential;
    std::vector<std::vector<cplx>> coeffs;
    coeffs.reserve(3 * r.rwg.size() + 1);
    std::vector<PotentialTerm> terms;
    std::vector<std::pair<std::vector<CVec3>*, cplx>> target; // where each term goes, factor
    for (size_t c = 0; c < r.rwg.size(); ++c)
    {
        const auto& R = *r.rwg[c];
        const int off = r.rwg_offset[c];
        std::vector<cplx> g_reaction(R.ndofs), g_total(R.ndofs), e(R.ndofs);
        for (int i = 0; i < R.ndofs; ++i)
        {
            // RWG coefficients of n x H are -h (edge circulations)
            g_total[i] = -r.h[off + i];
            g_reaction[i] = -(r.h[off + i] - r.hs[off + i]);
            e[i] = r.e[off + i];
        }
        coeffs.push_back(std::move(g_reaction));
        terms.push_back({K::CurlVectorSingleLayer, &R, &coeffs.back()});
        target.push_back({&Hr, 1.0});
        coeffs.push_back(std::move(g_total));
        terms.push_back({K::VectorSingleLayer, &R, &coeffs.back()});
        target.push_back({&Ar, mu0});
        coeffs.push_back(std::move(e));
        terms.push_back({K::CurlVectorSingleLayer, &R, &coeffs.back()});
        target.push_back({&Ar, cplx(0, 1.0 / w)});
    }
    // - grad S(n . H_r), n . H_r = -dn psi = -q
    std::vector<cplx> normal_reaction(r.q.size());
    for (size_t i = 0; i < r.q.size(); ++i)
    {
        normal_reaction[i] = -r.q[i];
    }
    coeffs.push_back(std::move(normal_reaction));
    terms.push_back({K::GradientSingleLayer, r.p0.get(), &coeffs.back()});
    target.push_back({&Hr, -1.0});
    const auto potentials = evaluate_vector_potentials(KernelKind::Laplace, 0.0, terms, pts);
    for (size_t t = 0; t < terms.size(); ++t)
    {
        add_into(*target[t].first, potentials[t], target[t].second);
    }
}
} // namespace

FieldSample3D sample_eddy3d(const Eddy3DResult& r, const Eddy3DConfig& cfg, const std::vector<Vec3>& points)
{
    profile::Scope scope("eddy3d field evaluation");
    const Mesh& m = *r.surface;
    const double w = r.omega;
    FieldSample3D out;
    const size_t np = points.size();
    out.domain.assign(np, cfg.air_domain);
    out.H.assign(np, CVec3{});
    out.B.assign(np, CVec3{});
    out.A.assign(np, CVec3{});
    out.E.assign(np, CVec3{});
    out.J.assign(np, CVec3{});
    // inside / outside: the solid angle of each conductor surface seen from the point
    std::vector<std::vector<std::pair<int, int>>> boundaries;
    for (const auto& c : cfg.conductors)
    {
        boundaries.push_back(m.boundary_of(c.domain));
    }
#pragma omp parallel for schedule(dynamic, 256)
    for (size_t i = 0; i < np; ++i)
    {
        for (size_t c = 0; c < cfg.conductors.size(); ++c)
        {
            if (std::abs(winding_number(m, boundaries[c], points[i])) > 0.5)
            {
                out.domain[i] = cfg.conductors[c].domain;
            }
        }
    }
    // air
    {
        std::vector<Vec3> pts;
        std::vector<size_t> idx;
        for (size_t i = 0; i < np; ++i)
        {
            if (out.domain[i] == cfg.air_domain)
            {
                pts.push_back(points[i]);
                idx.push_back(i);
            }
        }
        std::vector<CVec3> Hr, Ar;
        air_fields(r, pts, Hr, Ar);
        for (size_t k = 0; k < pts.size(); ++k)
        {
            const CVec3 Hs = cfg.source(pts[k]);
            const CVec3 As = cfg.source_potential ? cfg.source_potential(pts[k]) : CVec3{};
            for (int d = 0; d < 3; ++d)
            {
                out.H[idx[k]][d] = Hs[d] + Hr[k][d];
                out.B[idx[k]][d] = mu0 * out.H[idx[k]][d];
                out.A[idx[k]][d] = mu0 * As[d] + Ar[k][d];
            }
        }
    }
    // conductors
    for (size_t c = 0; c < cfg.conductors.size(); ++c)
    {
        const auto& cd = cfg.conductors[c];
        std::vector<Vec3> pts;
        std::vector<size_t> idx;
        for (size_t i = 0; i < np; ++i)
        {
            if (out.domain[i] == cd.domain)
            {
                pts.push_back(points[i]);
                idx.push_back(i);
            }
        }
        if (pts.empty())
        {
            continue;
        }
        const double mu = mu0 * cd.mu_r;
        const cplx k = wavenumber_from_k2(cplx(0, -w * mu * cd.sigma));
        const auto& R = *r.rwg[c];
        const int off = r.rwg_offset[c];
        std::vector<cplx> e(R.ndofs), j(R.ndofs);
        for (int i = 0; i < R.ndofs; ++i)
        {
            e[i] = r.e[off + i];
            // j = n x curl E = -i w mu (n x H), and the RWG coefficients of n x H are -h
            j[i] = cplx(0, w * mu) * r.h[off + i];
        }
        // surface divergences of e and j as P0 functions on the conductor's cells
        auto p0 = make_space(r.surface, SpaceKind::P0, R.cells, R.topo);
        std::vector<cplx> div_e(p0->ndofs, 0.0), div_j(p0->ndofs, 0.0);
        for (size_t slot = 0; slot < R.cells.size(); ++slot)
        {
            const int cell = R.cells[slot];
            const int p0_dof = p0->dofs[p0->slot_of_cell[cell]][0];
            const double area = cell_measure(m, cell);
            for (int l = 0; l < R.nlocal(int(slot)); ++l)
            {
                const int dof = R.dofs[slot][l];
                if (dof >= 0)
                {
                    div_e[p0_dof] += R.signs[slot][l] / area * e[dof];
                    div_j[p0_dof] += R.signs[slot][l] / area * j[dof];
                }
            }
        }
        using K = FieldPotential;
        const auto potentials = evaluate_vector_potentials(KernelKind::Helmholtz, k,
                                                           {{K::CurlVectorSingleLayer, &R, &e},
                                                            {K::VectorSingleLayer, &R, &j},
                                                            {K::GradientSingleLayer, p0.get(), &div_j},
                                                            {K::VectorSingleLayer, &R, &e},
                                                            {K::GradientSingleLayer, p0.get(), &div_e},
                                                            {K::CurlVectorSingleLayer, &R, &j}},
                                                           pts);
        const auto& curl_e = potentials[0];
        const auto& sl_j = potentials[1];
        const auto& grad_div_j = potentials[2];
        const auto& sl_e = potentials[3];
        const auto& grad_div_e = potentials[4];
        const auto& curl_j = potentials[5];
        for (size_t q = 0; q < pts.size(); ++q)
        {
            for (int d = 0; d < 3; ++d)
            {
                const cplx E = -curl_e[q][d] - sl_j[q][d] - grad_div_j[q][d] / (k * k);
                const cplx curlE = -k * k * sl_e[q][d] - grad_div_e[q][d] - curl_j[q][d];
                out.E[idx[q]][d] = E;
                out.J[idx[q]][d] = cd.sigma * E;
                out.H[idx[q]][d] = cplx(0, 1.0 / (w * mu)) * curlE;
                out.B[idx[q]][d] = mu * out.H[idx[q]][d];
            }
        }
    }
    return out;
}

std::vector<Vec3> circle_polygon(Vec3 center, Vec3 axis, double radius, int n)
{
    axis = normalized(axis);
    Vec3 e1 = std::abs(axis[0]) < 0.9 ? vec3(1, 0, 0) : vec3(0, 1, 0);
    e1 = normalized(e1 - dot(e1, axis) * axis);
    const Vec3 e2 = cross(axis, e1);
    std::vector<Vec3> pts;
    for (int i = 0; i < n; ++i)
    {
        const double t = 2 * pi * i / n;
        pts.push_back(center + radius * std::cos(t) * e1 + radius * std::sin(t) * e2);
    }
    return pts;
}

CoilSignal eddy3d_coil(const Eddy3DResult& r, const Eddy3DConfig& cfg, const std::vector<Vec3>& loop,
                       int points_per_segment)
{
    MESH_BEM_CHECK(loop.size() >= 3, "a coil needs at least 3 corners");
    profile::Scope scope("eddy3d receiver coil");
    const auto& g = quad::gauss_legendre(points_per_segment);
    std::vector<Vec3> pts, dls;
    for (size_t s = 0; s < loop.size(); ++s)
    {
        const Vec3 a = loop[s], b = loop[(s + 1) % loop.size()];
        for (size_t q = 0; q < g.size(); ++q)
        {
            pts.push_back(a + g.x[q] * (b - a));
            dls.push_back(g.w[q] * (b - a));
        }
    }
    std::vector<CVec3> Hr, Ar;
    air_fields(r, pts, Hr, Ar);
    CoilSignal sig;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        const CVec3 As = cfg.source_potential ? cfg.source_potential(pts[i]) : CVec3{};
        for (int d = 0; d < 3; ++d)
        {
            sig.flux_source += mu0 * As[d] * dls[i][d];
            sig.flux_reaction += Ar[i][d] * dls[i][d];
        }
    }
    sig.flux = sig.flux_source + sig.flux_reaction;
    sig.emf = cplx(0, -r.omega) * sig.flux;
    return sig;
}

std::vector<cplx> eddy3d_air_potential(const Eddy3DResult& r, const std::vector<Vec3>& points)
{
    // exterior representation with n pointing into the air: psi = D(psi) - S(dn psi)
    const auto potentials = evaluate_vector_potentials(
        KernelKind::Laplace, 0.0,
        {{FieldPotential::DoubleLayer, r.p1.get(), &r.psi}, {FieldPotential::SingleLayer, r.p0.get(), &r.q}}, points);
    std::vector<cplx> out(points.size());
    for (size_t i = 0; i < points.size(); ++i)
    {
        out[i] = potentials[0][i][0] - potentials[1][i][0];
    }
    return out;
}

} // namespace mesh_tools::bem

namespace mesh_tools::bem
{

void save_eddy3d(const std::string& path, const Eddy3DResult& r, const Eddy3DConfig& cfg,
                 const MeshWriteOptions& options)
{
    write_mesh(path, *r.surface, eddy3d_state(r, cfg), options);
}

Fields eddy3d_state(const Eddy3DResult& r, const Eddy3DConfig& cfg)
{
    MESH_BEM_CHECK(!cfg.source_spec.empty() || !cfg.source,
                "save_eddy3d: the source must be given as Eddy3DConfig::source_spec to be stored");
    Fields fields = r.fields;
    auto global = [&](const std::string& name, std::vector<double> v, int nc = 1) {
        fields.push_back(Field::global("mesh_bem_" + name, std::move(v), nc));
    };
    global("format_version", {1.0});
    global("frequency", {cfg.frequency});
    global("air_domain", {double(cfg.air_domain)});
    std::vector<double> conductors;
    for (const auto& c : cfg.conductors)
    {
        conductors.insert(conductors.end(), {double(c.domain), c.sigma, c.mu_r});
    }
    global("conductors", conductors, 3);
    const auto& H0 = cfg.source_spec.uniform_H;
    global("source_uniform_H", {H0[0].real(), H0[0].imag(), H0[1].real(), H0[1].imag(), H0[2].real(), H0[2].imag()}, 2);
    std::vector<double> coils;
    for (const auto& c : cfg.source_spec.coils)
    {
        coils.insert(coils.end(), {c.center[0], c.center[1], c.center[2], c.axis[0], c.axis[1], c.axis[2], c.radius,
                                   c.current.real(), c.current.imag()});
    }
    if (!coils.empty())
    {
        global("source_coils", coils, 9);
    }
    // edge dofs keyed by the node numbers of their edge (independent of the cell order)
    std::vector<double> edge_nodes;
    for (size_t c = 0; c < r.rwg.size(); ++c)
    {
        for (int i = 0; i < r.rwg[c]->ndofs; ++i)
        {
            const auto& e = r.rwg[c]->topo->edges[r.rwg[c]->parent_id[i]];
            edge_nodes.insert(edge_nodes.end(), {double(e[0]), double(e[1])});
        }
    }
    global("edge_nodes", edge_nodes, 2);
    fields.push_back(Field::global("mesh_bem_e", r.e));
    fields.push_back(Field::global("mesh_bem_h", r.h));
    fields.push_back(Field::global("mesh_bem_hs", r.hs));
    if (!r.loop_currents.empty())
    {
        fields.push_back(Field::global("mesh_bem_loop_currents", r.loop_currents));
    }
    return fields;
}

std::pair<Eddy3DResult, Eddy3DConfig> load_eddy3d(const std::string& path)
{
    auto [mesh, fields] = read_mesh_and_fields(path);
    return load_eddy3d(std::move(mesh), fields, "'" + path + "'");
}

std::pair<Eddy3DResult, Eddy3DConfig> load_eddy3d(Mesh mesh, const Fields& fields, const std::string& what)
{
    auto global = [&](const std::string& name) -> const Field& {
        const Field* f = find_field(fields, "mesh_bem_" + name, Field::Location::Global);
        MESH_BEM_CHECK(f, "load_eddy3d: " + what + " has no mesh_bem_" + name + " (not written by save_eddy3d?)");
        return *f;
    };
    Eddy3DConfig cfg;
    cfg.frequency = global("frequency").real.at(0);
    cfg.air_domain = int(global("air_domain").real.at(0));
    const auto& cond = global("conductors").real;
    for (size_t i = 0; i + 2 < cond.size(); i += 3)
    {
        cfg.conductors.push_back({.domain = int(cond[i]), .sigma = cond[i + 1], .mu_r = cond[i + 2]});
    }
    const auto& H0 = global("source_uniform_H").real;
    cfg.source_spec.uniform_H = CVec3{{cplx(H0[0], H0[1]), cplx(H0[2], H0[3]), cplx(H0[4], H0[5])}};
    if (const Field* coils = find_field(fields, "mesh_bem_source_coils", Field::Location::Global))
    {
        const auto& v = coils->real;
        for (size_t i = 0; i + 8 < v.size(); i += 9)
        {
            cfg.source_spec.coils.push_back({vec3(v[i], v[i + 1], v[i + 2]), vec3(v[i + 3], v[i + 4], v[i + 5]),
                                             v[i + 6], cplx(v[i + 7], v[i + 8])});
        }
    }
    cfg.source = cfg.source_spec.field();
    cfg.source_potential = cfg.source_spec.potential();

    Eddy3DResult r;
    r.omega = 2 * pi * cfg.frequency;
    auto surf = std::make_shared<Mesh>(std::move(mesh));
    r.surface = surf;
    auto topo = std::make_shared<Topology>(build_topology(*surf));
    r.p1 = make_space(surf, SpaceKind::P1, {}, topo);
    r.p0 = make_space(surf, SpaceKind::P0, {}, topo);
    int ne = 0;
    for (const auto& c : cfg.conductors)
    {
        std::vector<int> cells;
        for (size_t k = 0; k < surf->num_cells(); ++k)
        {
            if (surf->dom_minus[k] == c.domain)
            {
                cells.push_back(int(k));
            }
        }
        r.rwg.push_back(make_space(surf, SpaceKind::RWG, cells, topo));
        r.rwg_offset.push_back(ne);
        ne += r.rwg.back()->ndofs;
    }
    // coefficients: saved dof k sits on edge (a, b); find the dof of that edge now
    std::map<std::pair<int, int>, int> position_of_edge;
    for (size_t c = 0; c < r.rwg.size(); ++c)
    {
        for (int i = 0; i < r.rwg[c]->ndofs; ++i)
        {
            const auto& e = topo->edges[r.rwg[c]->parent_id[i]];
            position_of_edge[{e[0], e[1]}] = r.rwg_offset[c] + i;
        }
    }
    const auto& edges = global("edge_nodes").real;
    const auto& e_saved = global("e").complex;
    const auto& h_saved = global("h").complex;
    const auto& hs_saved = global("hs").complex;
    MESH_BEM_CHECK(int(e_saved.size()) == ne && edges.size() == 2 * e_saved.size(),
                "load_eddy3d: the saved coefficients do not match the mesh");
    r.e.assign(ne, 0.0);
    r.h.assign(ne, 0.0);
    r.hs.assign(ne, 0.0);
    for (int k = 0; k < ne; ++k)
    {
        // (std::minmax of temporaries would return dangling references)
        const int node_a = int(edges[2 * k]), node_b = int(edges[2 * k + 1]);
        const auto it = position_of_edge.find({std::min(node_a, node_b), std::max(node_a, node_b)});
        MESH_BEM_CHECK(it != position_of_edge.end(), "load_eddy3d: unknown edge in the saved coefficients");
        r.e[it->second] = e_saved[k];
        r.h[it->second] = h_saved[k];
        r.hs[it->second] = hs_saved[k];
    }
    const Field* psi = find_field(fields, "psi", Field::Location::Node);
    const Field* q = find_field(fields, "dn_psi", Field::Location::Cell);
    MESH_BEM_CHECK(psi && q, "load_eddy3d: psi / dn_psi missing");
    r.psi.resize(r.p1->ndofs);
    for (int i = 0; i < r.p1->ndofs; ++i)
    {
        r.psi[i] = psi->complex[r.p1->parent_id[i]];
    }
    r.q = q->complex;
    if (const Field* lc = find_field(fields, "mesh_bem_loop_currents", Field::Location::Global))
    {
        r.loop_currents = lc->complex;
    }
    r.genus = int(r.loop_currents.size());
    for (const auto& f : fields)
    {
        if (f.location != Field::Location::Global)
        {
            r.fields.push_back(f);
        }
    }
    return {std::move(r), std::move(cfg)};
}

} // namespace mesh_tools::bem

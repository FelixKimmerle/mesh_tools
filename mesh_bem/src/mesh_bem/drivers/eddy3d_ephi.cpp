// The E-phi driver (see eddy3d_ephi.hpp): the same steps as mesh_bem/drivers/eddy3d_ephi.py.
#include "eddy3d_ephi.hpp"

#include <mesh_bem/api/operators.hpp>
#include <mesh_bem/core/profile.hpp>
#include <mesh_bem/kernel/kernels.hpp>
#include <mesh_bem/linalg/gmres.hpp>
#include <mesh_bem/topology/cohomology.hpp>

#include <chrono>
#include <cstdio>

namespace mesh_tools::bem
{

namespace
{
using clock = std::chrono::steady_clock;

// sum_c alpha m_c m_c^T over the connected surfaces c (m_c: integrals of the P1 functions on c),
// padded with zeros for the cohomology unknowns; its diagonal is its near field (keeps the
// near-field preconditioner of the stabilised block regular)
OpPtr<cplx> mean_value_stabilisation(const std::vector<cplx>& m, const std::vector<int>& comp, int ncomp,
                                     double alpha, int pad)
{
    const int nv = int(m.size()), n = nv + pad;
    auto op = std::make_shared<LinearOperator<cplx>>();
    op->rows = op->cols = n;
    op->apply = [m, comp, ncomp, alpha, nv, n](const cplx* x, cplx* y) {
        std::vector<cplx> s(ncomp, 0.0);
        for (int i = 0; i < nv; ++i)
        {
            s[comp[i]] += m[i] * x[i];
        }
        std::fill(y, y + n, cplx(0));
        for (int i = 0; i < nv; ++i)
        {
            y[i] = alpha * m[i] * s[comp[i]];
        }
    };
    op->apply_transpose = op->apply; // symmetric
    op->near_field = [m, alpha, nv, n] {
        SparseEntries<cplx> e;
        e.rows = e.cols = n;
        for (int i = 0; i < nv; ++i)
        {
            e.add(i, i, alpha * m[i] * m[i]);
        }
        return e;
    };
    op->dense = [op_apply = op->apply, n] {
        Matrix<cplx> M(n, n);
        std::vector<cplx> x(n, 0.0);
        for (int j = 0; j < n; ++j)
        {
            x[j] = 1.0;
            op_apply(x.data(), M.col(j));
            x[j] = 0.0;
        }
        return M;
    };
    return op;
}

std::vector<cplx> concat(const std::vector<std::vector<cplx>>& parts)
{
    std::vector<cplx> out;
    for (const auto& p : parts)
    {
        out.insert(out.end(), p.begin(), p.end());
    }
    return out;
}
} // namespace

EddySolution eddy3d_ephi(const Mesh& in, const EddyScene& cfg_in, const EPhiOptions& opt)
{
    MESH_BEM_CHECK(in.dim == 3, "eddy3d_ephi needs a 3D surface mesh");
    EddyScene cfg = cfg_in;
    if (!cfg.source && !cfg.source_spec.empty())
    {
        cfg.source = cfg.source_spec.field();
        cfg.source_potential = cfg.source_spec.potential();
    }
    MESH_BEM_CHECK(bool(cfg.source) && bool(cfg.source_potential),
                   "eddy3d_ephi needs a source field and its vector potential");
    for (const auto& c : cfg.conductors)
    {
        MESH_BEM_CHECK(!c.driven, "eddy3d_ephi: driven rings are not implemented (use eddy3d_hpsi)");
    }
    for (const auto& w : cfg.source_spec.wires)
    {
        MESH_BEM_CHECK(!w.voltage_driven, "eddy3d_ephi: voltage-driven wires are not implemented (use eddy3d_hpsi)");
    }
    profile::Scope scope("eddy3d_ephi");
    const auto t0 = clock::now();
    const double w = 2 * pi * cfg.frequency, mu0 = cfg.mu0;
    const Compression compression = opt.solver.hmatrix ? Compression::hmat(opt.solver.hopt) : Compression::dense();
    const QuadOptions& quad = opt.solver.quad;
    EddySolution r;
    r.omega = w;
    r.mu0 = mu0;

    // 1. surfaces and spaces: the conductor boundaries, normals into the air -----------------------
    auto surf = std::make_shared<Mesh>();
    surf->dim = 3;
    surf->nodes = in.nodes;
    const size_t ncond = cfg.conductors.size();
    std::vector<std::vector<int>> cells_of(ncond);
    for (size_t c = 0; c < ncond; ++c)
    {
        const DomainBoundary b = domain_boundary(in, cfg.conductors[c].domain);
        MESH_BEM_CHECK(!b.cell_ids.empty(), "conductor domain without boundary cells");
        for (size_t k = 0; k < b.mesh->num_cells(); ++k)
        {
            MESH_BEM_CHECK(b.mesh->dom_plus[k] == cfg.air_domain, "every conductor must be surrounded by air");
            cells_of[c].push_back(int(surf->num_cells()));
            surf->add_cell(b.mesh->types[k], b.mesh->cells[k], cfg.conductors[c].domain, cfg.air_domain);
        }
    }
    r.surface = surf;
    const auto topo = std::make_shared<Topology>(build_topology(*surf));
    MESH_BEM_CHECK(topo->boundary_edges.empty(), "conductor surfaces must be closed");
    r.p1 = make_space(surf, SpaceKind::P1, {}, topo);
    r.p0 = make_space(surf, SpaceKind::P0, {}, topo);
    const int nv = r.p1->ndofs;
    int ne = 0;
    std::vector<OpPtr<cplx>> T(ncond), D(ncond);
    for (size_t c = 0; c < ncond; ++c)
    {
        r.rwg.push_back(make_space(surf, SpaceKind::RWG, cells_of[c], topo));
        r.rwg_offset.push_back(ne);
        ne += r.rwg[c]->ndofs;
        T[c] = sparse(gradient_matrix(*r.p1, *r.rwg[c]));   // P1 -> RWG: curl_Gamma phi = T phi
        D[c] = sparse(divergence_matrix(*r.rwg[c], *r.p0)); // RWG -> P0
    }

    // 2. source data: loads of the source field, and h_s / q_s for the traces -------------------
    const BatchFieldFn Hs = batch(cfg.source), As = batch(cfg.source_potential);
    std::vector<std::vector<cplx>> load_H(ncond), load_A(ncond), hs(ncond);
    for (size_t c = 0; c < ncond; ++c)
    {
        load_H[c] = tangential_load(*r.rwg[c], Hs); // <H_s, f_i>
        load_A[c] = tangential_load(*r.rwg[c], As); // <A_s, f_m>
        for (auto& v : load_H[c])
        {
            v *= cplx(0, w * mu0);
        }
        for (auto& v : load_A[c])
        {
            v *= cplx(0, -w * mu0);
        }
        hs[c] = edge_circulations(*r.rwg[c], Hs);
    }
    const std::vector<cplx> qs = normal_components(*r.p0, Hs);

    // 3. topology: the cohomology basis from the connectivity alone (no classification) -----------
    const SurfaceCohomology coh = surface_cohomology(*surf, *topo);
    const int g2 = int(coh.generators.size());
    std::vector<OpPtr<cplx>> Tt(ncond);
    for (size_t c = 0; c < ncond; ++c)
    {
        Tt[c] = g2 ? block_operator<cplx>({{T[c], sparse(cochain_matrix(coh, *r.rwg[c]))}}) : T[c];
    }

    // 4. operators: the air (k = 0, all conductors together) and each conductor (k_c) -------------
    const auto V0 = assemble(OperatorKind::SingleLayer, r.p0, r.p0, 0.0, compression, quad);
    // M1: the MFIE of the first row (-M1^T Tt), M2: of the second row (Tt^T M2); they differ only for
    // conductors with the impedance condition
    std::vector<std::vector<OpPtr<cplx>>> Nb(ncond, std::vector<OpPtr<cplx>>(ncond)), M1b = Nb, M2b = Nb, Ab = Nb;
    for (size_t c = 0; c < ncond; ++c)
    {
        const auto& cd = cfg.conductors[c];
        const double mu = mu0 * cd.mu_r;
        // the conductor's own terms: interior Calderon (k_c operators) or the impedance condition, whose
        // interior identities reduce to 1/2 Mx lambda' (first row; by M e = Zs Mx h a local term in u)
        // and -1/2 Mx u (second row)
        OpPtr<cplx> N_own, M1_own, M2_own, A_own;
        if (cd.impedance_bc)
        {
            const cplx Zs = std::sqrt(cplx(0, w * mu / cd.sigma));
            N_own = sum<cplx>({{cplx(0, w * mu0) / (2.0 * Zs), sparse(mass(*r.rwg[c], *r.rwg[c]))}});
            M2_own = sum<cplx>({{-0.5, sparse(mass(*r.rwg[c], *r.rwg[c], true))}});
        }
        else
        {
            const cplx k = wavenumber_from_k2(cplx(0, -w * mu * cd.sigma));
            const auto E = assemble(OperatorKind::MaxwellEFIE, r.rwg[c], r.rwg[c], k, compression, quad);
            const auto Mk = assemble(OperatorKind::MaxwellMFIE, r.rwg[c], r.rwg[c], k, compression, quad);
            N_own = sum<cplx>({{-1.0 / cd.mu_r, E}});         // N^kappa / mu_r = -EFIE_k / mu_r
            M1_own = M2_own = Mk;
            A_own = sum<cplx>({{cd.mu_r / (k * k), E}}); // mu_r A^kappa = mu_r EFIE_k / k^2
        }
        auto plus = [](const OpPtr<cplx>& a, const OpPtr<cplx>& own) {
            return own ? sum<cplx>({{1.0, a}, {1.0, own}}) : a;
        };
        for (size_t d = 0; d < ncond; ++d)
        {
            const auto A0 = assemble(OperatorKind::VectorSingleLayer, r.rwg[c], r.rwg[d], 0.0, compression, quad);
            const auto M0 = assemble(OperatorKind::MaxwellMFIE, r.rwg[c], r.rwg[d], 0.0, compression, quad);
            const auto N0 = product<cplx>(transpose(D[c]), product<cplx>(V0, D[d]));
            if (c == d)
            {
                Nb[c][c] = plus(N0, N_own);
                M1b[c][c] = plus(M0, M1_own);
                M2b[c][c] = plus(M0, M2_own);
                Ab[c][c] = plus(A0, A_own);
            }
            else
            {
                Nb[c][d] = N0, M1b[c][d] = M2b[c][d] = M0, Ab[c][d] = A0;
            }
        }
        if (opt.solver.verbose)
        {
            std::printf("  conductor %d: %d RWG dofs%s, %.2fs\n", cd.domain, r.rwg[c]->ndofs,
                        cd.impedance_bc ? ", impedance condition" : "",
                        std::chrono::duration<double>(clock::now() - t0).count());
        }
    }
    const auto N = block_operator<cplx>(Nb), M1 = block_operator<cplx>(M1b), M2 = block_operator<cplx>(M2b),
               A = block_operator<cplx>(Ab);
    std::vector<std::vector<OpPtr<cplx>>> tt_rows;
    for (const auto& t : Tt)
    {
        tt_rows.push_back({t});
    }
    const auto Ttall = block_operator<cplx>(tt_rows); // all RWG dofs x (P1 + 2g)

    // 5. the system: Mylonas (2.44) with the cohomology columns; constants of phi stabilised --------
    const auto S = product<cplx>(transpose(Ttall), product<cplx>(A, Ttall));
    std::vector<cplx> m(nv, 0.0);
    std::vector<int> comp(nv, 0);
    {
        const auto M01 = mass_matrix(*r.p0, *r.p1);
        for (size_t t = 0; t < M01.v.size(); ++t)
        {
            m[M01.c[t]] += M01.v[t];
            comp[M01.c[t]] = topo->component[r.p0->cells[M01.r[t]]];
        }
    }
    double scale = 0, mm = 0;
    {
        std::vector<cplx> ei(S->cols, 0.0), si(S->rows);
        for (int i = 0; i < std::min(nv, 8); ++i)
        {
            ei[i] = 1.0;
            S->apply(ei.data(), si.data());
            scale = std::max(scale, std::abs(si[i]));
            ei[i] = 0.0;
        }
        for (auto v : m)
        {
            mm += std::norm(v);
        }
    }
    const auto stab = mean_value_stabilisation(m, comp, topo->num_components, scale / mm * nv, g2);
    const auto system = block_operator<cplx>(
        {{N, sum<cplx>({{-1.0, product<cplx>(transpose(M1), Ttall)}})},
         {product<cplx>(transpose(Ttall), M2), sum<cplx>({{1.0, S}, {1.0, stab}})}});
    std::vector<cplx> b = concat(load_H);
    {
        const auto la = concat(load_A);
        std::vector<cplx> ta(Ttall->cols);
        Ttall->apply_transpose(la.data(), ta.data());
        b.insert(b.end(), ta.begin(), ta.end());
    }
    r.assembly_seconds = std::chrono::duration<double>(clock::now() - t0).count();

    // 6. solve ------------------------------------------------------------------------------------
    const auto t1 = clock::now();
    std::vector<cplx> x;
    if (!opt.solver.hmatrix)
    {
        profile::Scope s("densify + LU");
        x = lu_factor(to_dense(*system)).solve(std::span<const cplx>(b));
    }
    else
    {
        profile::Scope s("GMRES");
        const auto P = near_field_preconditioner(*system, opt.solver.preconditioner, opt.solver.preconditioner_drop);
        const auto g = gmres(*system, b, x, opt.solver.gopt, P.get());
        r.iterations = g.iterations;
        if (opt.solver.verbose)
        {
            std::printf("  gmres: %d iterations, residual %.2e\n", g.iterations, g.residual);
        }
    }
    r.solve_seconds = std::chrono::duration<double>(clock::now() - t1).count();
    r.unknowns = int(b.size());

    // 7. the traces: e = n x E = -u, h = tangential H = i / (omega mu0) lambda' -------------------------
    r.e.assign(x.begin(), x.begin() + ne);
    for (auto& v : r.e)
    {
        v = -v;
    }
    r.h.assign(ne, 0.0);
    Ttall->apply(x.data() + ne, r.h.data());
    for (auto& v : r.h)
    {
        v *= cplx(0, 1.0 / (w * mu0));
    }
    finalize_solution(r, cfg, concat(hs), qs);
    return r;
}

} // namespace mesh_tools::bem

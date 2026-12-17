// The single-trace driver (see transmission_stf.hpp): the same steps as
// mesh_bem/drivers/transmission_stf.py.
#include "transmission_stf.hpp"

#include <mesh_bem/api/operators.hpp>
#include <mesh_bem/core/profile.hpp>
#include <mesh_bem/linalg/gmres.hpp>

#include <chrono>
#include <cstdio>

namespace mesh_tools::bem
{

namespace
{
using clock = std::chrono::steady_clock;
double seconds_since(clock::time_point t)
{
    return std::chrono::duration<double>(clock::now() - t).count();
}

// a complex (rows x cols) sparse operator from (row, col, value) entries
OpPtr<cplx> sparse_complex(int rows, int cols, const std::vector<int>& r, const std::vector<int>& c,
                           const std::vector<cplx>& v)
{
    return sparse_operator<cplx>(
        std::make_shared<SparseMatrix<cplx>>(SparseMatrix<cplx>::from_triplets(rows, cols, r, c, v)));
}

std::vector<cplx> apply(const LinearOperator<cplx>& A, const std::vector<cplx>& x)
{
    std::vector<cplx> y(A.rows);
    A.apply(x.data(), y.data());
    return y;
}
} // namespace

TransmissionResult transmission_stf(MeshPtr mesh, const std::vector<TransmissionDomain>& domains,
                                    const std::vector<Excitation>& excitations, const TransmissionOptions& opt)
{
    profile::Scope scope("transmission_stf");
    const auto t0 = clock::now();
    mesh->validate();
    const SolverOptions& so = opt.solver;
    const Compression compression = so.hmatrix ? Compression::hmat(so.hopt) : Compression::dense();
    TransmissionResult res;

    // 1. the skeleton spaces: u in P1, lambda in P0 -----------------------------------------------
    auto topo = std::make_shared<Topology>(build_topology(*mesh));
    res.p1 = make_space(mesh, SpaceKind::P1, {}, topo);
    res.p0 = make_space(mesh, SpaceKind::P0, {}, topo);
    const int n1 = res.p1->ndofs, n0 = res.p0->ndofs, n = n1 + n0;

    std::vector<std::pair<cplx, OpPtr<cplx>>> terms; // sum_k E_k B_k E_k^T
    std::vector<cplx> rhs(n, 0.0);
    std::vector<std::vector<cplx>> columns, rows; // floating constants: border column / row
    std::vector<cplx> rhs_constants;
    std::vector<int> const_index(domains.size(), -1);
    for (size_t d = 0; d < domains.size(); ++d)
    {
        const TransmissionDomain& dom = domains[d];
        // 2. the domain's traces and their place in the skeleton ----------------------------------
        const DomainTraces dt = domain_traces(*res.p1, *res.p0, dom.id);
        if (dt.boundary.cell_ids.empty())
        {
            continue;
        }
        profile::Scope domain_scope("domain " + std::to_string(dom.id));
        const auto E = block_operator<cplx>({{sparse(dt.P1), nullptr}, {nullptr, sparse(dt.P0)}});

        // 3. its Calderon operators (kernel of k_k, normals out of the domain) ----------------------
        const auto V = assemble(OperatorKind::SingleLayer, dt.q0, dt.q0, dom.k, compression, so.quad);
        const auto K = assemble(OperatorKind::DoubleLayer, dt.q0, dt.q1, dom.k, compression, so.quad);
        const auto W = assemble(OperatorKind::Hypersingular, dt.q1, dt.q1, dom.k, compression, so.quad);
        const auto B = block_operator<cplx>({{sum<cplx>({{dom.alpha, W}}), transpose(K)},
                                             {sum<cplx>({{-1.0, K}}), sum<cplx>({{1.0 / dom.alpha, V}})}});
        terms.push_back({1.0, product<cplx>(E, product<cplx>(B, transpose(E)))});
        if (so.verbose)
        {
            std::printf("  domain %d: %d cells, %.2fs\n", dom.id, int(dt.boundary.cell_ids.size()), seconds_since(t0));
        }

        // 4. the incident fields of the domain: [-a <dn u_inc, v>; -<u_inc, mu>] -------------------
        for (const auto& ex : excitations)
        {
            if (ex.domain != dom.id)
            {
                continue;
            }
            auto local = normal_load(*dt.q1, batch(ex.grad));
            for (auto& v : local)
            {
                v *= -dom.alpha;
            }
            for (const cplx v : scalar_load(*dt.q0, scalar_batch(ex.u)))
            {
                local.push_back(-v);
            }
            const auto global = apply(*E, local);
            for (int i = 0; i < n; ++i)
            {
                rhs[i] += global[i];
            }
        }

        // 5. a floating constant: column E [-a W 1; K 1 + 1/2 M 1], row -P0 |cells| -------------------
        if (dom.floating_constant)
        {
            const std::vector<cplx> ones(dt.q1->ndofs, 1.0);
            std::vector<cplx> local = apply(*W, ones);
            for (auto& v : local)
            {
                v *= -dom.alpha;
            }
            const auto K1 = apply(*K, ones);
            const auto M1 = apply(*sparse(mass(*dt.q0, *dt.q1)), ones);
            for (int i = 0; i < dt.q0->ndofs; ++i)
            {
                local.push_back(K1[i] + 0.5 * M1[i]);
            }
            const auto col = apply(*E, local);
            if (dom.constant)
            {
                for (int i = 0; i < n; ++i)
                {
                    rhs[i] -= col[i] * (*dom.constant);
                }
                continue;
            }
            std::vector<cplx> measures;
            for (const double a : basis_integrals(*dt.q0))
            {
                measures.push_back(-a);
            }
            std::vector<cplx> row(n0);
            sparse(dt.P0)->apply(measures.data(), row.data());
            row.insert(row.begin(), n1, 0.0);
            const_index[d] = int(columns.size());
            columns.push_back(col);
            rows.push_back(row);
            rhs_constants.push_back(dom.flux);
        }
    }

    // 6. the system, bordered by the constants ------------------------------------------------------
    OpPtr<cplx> system = sum<cplx>(terms);
    const int nc = int(columns.size());
    if (nc)
    {
        std::vector<int> cr, cc, rr, rc;
        std::vector<cplx> cv, rv;
        for (int j = 0; j < nc; ++j)
        {
            for (int i = 0; i < n; ++i)
            {
                if (columns[j][i] != 0.0)
                {
                    cr.push_back(i), cc.push_back(j), cv.push_back(columns[j][i]);
                }
                if (rows[j][i] != 0.0)
                {
                    rr.push_back(j), rc.push_back(i), rv.push_back(rows[j][i]);
                }
            }
        }
        system = block_operator<cplx>(
            {{system, sparse_complex(n, nc, cr, cc, cv)}, {sparse_complex(nc, n, rr, rc, rv), nullptr}});
        rhs.insert(rhs.end(), rhs_constants.begin(), rhs_constants.end());
    }
    res.unknowns = n + nc;
    res.assembly_seconds = seconds_since(t0);

    // 7. solve -----------------------------------------------------------------------------------------
    const auto t1 = clock::now();
    std::vector<cplx> x;
    if (!so.hmatrix)
    {
        profile::Scope s("densify + LU");
        x = lu_factor(to_dense(*system)).solve(std::span<const cplx>(rhs));
    }
    else
    {
        profile::Scope s("GMRES");
        const auto P = near_field_preconditioner(*system, so.preconditioner, so.preconditioner_drop);
        const auto g = gmres(*system, rhs, x, so.gopt, P.get());
        res.iterations = g.iterations;
        res.residual = g.residual;
        if (so.verbose)
        {
            std::printf("  gmres: %d iterations, residual %.2e\n", g.iterations, g.residual);
        }
    }
    res.solve_seconds = seconds_since(t1);

    // 8. the traces and the constants of the domains ---------------------------------------------------
    res.u.assign(x.begin(), x.begin() + n1);
    res.lambda.assign(x.begin() + n1, x.begin() + n);
    for (size_t d = 0; d < domains.size(); ++d)
    {
        res.domain_ids.push_back(domains[d].id);
        if (domains[d].constant)
        {
            res.constants.push_back(*domains[d].constant);
        }
        else if (const_index[d] >= 0)
        {
            res.constants.push_back(x[n + const_index[d]]);
        }
        else
        {
            res.constants.push_back(0.0);
        }
    }
    return res;
}

} // namespace mesh_tools::bem

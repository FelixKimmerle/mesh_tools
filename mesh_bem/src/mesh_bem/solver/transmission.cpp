#include "transmission.hpp"

#include <mesh_bem/assembly/fast_potential.hpp>

#include <mesh_bem/assembly/basis.hpp>
#include <mesh_bem/assembly/potential.hpp>
#include <mesh_bem/core/profile.hpp>
#include <mesh_bem/quadrature/rules.hpp>

#include <chrono>
#include <cstdio>
#include <map>

namespace mesh_tools::bem
{

DomainBoundary domain_boundary(const Mesh& m, int id)
{
    DomainBoundary b;
    auto bm = std::make_shared<Mesh>();
    bm->dim = m.dim;
    bm->nodes = m.nodes; // same node numbering as the full mesh
    for (auto [c, s] : m.boundary_of(id))
    {
        Mesh one;
        auto v = m.cells[c];
        if (s < 0)
        {
            if (m.types[c] == CellType::Seg2)
            {
                std::swap(v[0], v[1]);
            }
            else if (m.types[c] == CellType::Tri3)
            {
                std::swap(v[1], v[2]);
            }
            else
            {
                std::swap(v[1], v[3]);
            }
        }
        const int other = s > 0 ? m.dom_plus[c] : m.dom_minus[c];
        bm->add_cell(m.types[c], v, id, other);
        b.cell_ids.push_back(c);
        b.sign.push_back(s);
    }
    b.mesh = bm;
    return b;
}

namespace
{
using clock = std::chrono::steady_clock;
double seconds_since(clock::time_point t)
{
    return std::chrono::duration<double>(clock::now() - t).count();
}

// one assembled operator: either dense or H-matrix, as LinearOperator + optional dense
struct Assembled
{
    OpPtr<cplx> op;
    std::shared_ptr<Matrix<cplx>> dense;
    OpPtr<cplx> transposed; // H-matrix path: the same H-matrix applied transposed
};

Assembled assemble(EvaluatorPtr<cplx> e, const SolverOptions& opt)
{
    Assembled a;
    if (opt.hmatrix)
    {
        auto H = std::make_shared<HMatrix<cplx>>(e, opt.hopt);
        if (opt.verbose)
        {
            std::printf("  H-matrix %d x %d: compression %.3f, max rank %d, %.2fs\n", H->rows(), H->cols(),
                        H->stats().compression, H->stats().max_rank, H->stats().assembly_seconds);
        }
        a.op = hmatrix_operator<cplx>(H);
        a.transposed = hmatrix_transpose_operator<cplx>(H);
    }
    else
    {
        a.dense = std::make_shared<Matrix<cplx>>(e->dense());
        a.op = dense_operator<cplx>(a.dense);
    }
    return a;
}
} // namespace

TransmissionResult solve_transmission(MeshPtr mesh, const std::vector<TransmissionDomain>& domains,
                                      const std::vector<Excitation>& excitations, const SolverOptions& opt)
{
    profile::Scope scope("transmission");
    const auto t0 = clock::now();
    const Mesh& m = *mesh;
    m.validate();
    TransmissionResult res;
    auto topo = std::make_shared<Topology>(build_topology(m));
    res.p1 = make_space(mesh, SpaceKind::P1, {}, topo);
    res.p0 = make_space(mesh, SpaceKind::P0, {}, topo);
    const int n1 = res.p1->ndofs, n0 = res.p0->ndofs;

    // node id -> global P1 dof (cell id -> P0 dof is the identity for all-cell spaces)
    std::vector<int> p1_of_node(m.num_nodes(), -1);
    for (int i = 0; i < n1; ++i)
    {
        p1_of_node[res.p1->parent_id[i]] = i;
    }

    // floating constants get extra unknowns after [u; lambda]
    std::vector<int> const_index(domains.size(), -1);
    int nconst = 0;
    for (size_t d = 0; d < domains.size(); ++d)
    {
        if (domains[d].floating_constant && !domains[d].constant)
        {
            const_index[d] = nconst++;
        }
    }
    const int N = n1 + n0 + nconst;
    res.unknowns = N;

    std::vector<cplx> rhs(N, 0.0);
    // the system is a sum over domains of embedded blocks; for the dense path we add them
    // straight into one matrix, for the H-matrix path we keep a list of operators
    Matrix<cplx> A;
    if (!opt.hmatrix)
    {
        A = Matrix<cplx>(N, N);
    }
    std::vector<std::pair<cplx, OpPtr<cplx>>> terms;

    auto add_block = [&](const Assembled& blk, const std::vector<int>& rmap, const std::vector<int>& cmap,
                         const std::vector<double>& rsign, const std::vector<double>& csign, cplx factor) {
        if (!opt.hmatrix)
        {
            const Matrix<cplx>& D = *blk.dense;
            for (int j = 0; j < D.cols; ++j)
            {
                for (int i = 0; i < D.rows; ++i)
                {
                    A(rmap[i], cmap[j]) += factor * rsign[i] * csign[j] * D(i, j);
                }
            }
        }
        else
        {
            // signs as diagonal scalings around the operator
            auto op = std::make_shared<LinearOperator<cplx>>();
            op->rows = N;
            op->cols = N;
            op->apply = [B = blk.op, rmap, cmap, rsign, csign, factor, N](const cplx* x, cplx* y) {
                std::vector<cplx> xl(cmap.size()), yl(rmap.size());
                for (size_t j = 0; j < cmap.size(); ++j)
                {
                    xl[j] = csign[j] * x[cmap[j]];
                }
                B->apply(xl.data(), yl.data());
                std::fill(y, y + N, cplx(0));
                for (size_t i = 0; i < rmap.size(); ++i)
                {
                    y[rmap[i]] += factor * rsign[i] * yl[i];
                }
            };
            if (blk.op->near_field)
            {
                op->near_field = [B = blk.op, rmap, cmap, rsign, csign, factor, N] {
                    const SparseEntries<cplx> local = B->near_field();
                    SparseEntries<cplx> e;
                    e.rows = e.cols = N;
                    for (size_t k = 0; k < local.value.size(); ++k)
                    {
                        const int i = local.row[k], j = local.col[k];
                        e.add(rmap[i], cmap[j], factor * rsign[i] * csign[j] * local.value[k]);
                    }
                    return e;
                };
            }
            terms.push_back({1.0, op});
        }
    };

    std::vector<std::vector<int>> const_columns; // filled below (dense path adds directly)
    for (size_t d = 0; d < domains.size(); ++d)
    {
        const auto& dom = domains[d];
        const DomainBoundary bnd = domain_boundary(m, dom.id);
        if (bnd.cell_ids.empty())
        {
            continue;
        }
        profile::Scope domain_scope("domain " + std::to_string(dom.id));
        auto ktopo = std::make_shared<Topology>(build_topology(*bnd.mesh));
        auto q1 = make_space(bnd.mesh, SpaceKind::P1, {}, ktopo);
        auto q0 = make_space(bnd.mesh, SpaceKind::P0, {}, ktopo);
        // local -> global maps and orientation signs (S_k)
        std::vector<int> map1(q1->ndofs), map0(q0->ndofs);
        std::vector<double> one1(q1->ndofs, 1.0), one0(q0->ndofs, 1.0), sgn0(q0->ndofs);
        for (int i = 0; i < q1->ndofs; ++i)
        {
            map1[i] = p1_of_node[q1->parent_id[i]];
        }
        for (int i = 0; i < q0->ndofs; ++i)
        {
            map0[i] = n1 + bnd.cell_ids[q0->parent_id[i]];
            sgn0[i] = bnd.sign[q0->parent_id[i]];
        }
        OperatorSpec spec;
        spec.kernel = dom.k == 0.0 ? KernelKind::Laplace : KernelKind::Helmholtz;
        spec.k = dom.k;
        spec.quad = opt.quad;
        spec.op = OperatorKind::SingleLayer;
        const auto V = assemble(make_complex_operator(spec, q0, q0), opt);
        spec.op = OperatorKind::DoubleLayer;
        auto Ke = make_complex_operator(spec, q0, q1);
        const auto K = assemble(Ke, opt);
        spec.op = OperatorKind::Hypersingular;
        const auto W = assemble(make_complex_operator(spec, q1, q1), opt);
        if (opt.verbose)
        {
            std::printf("  domain %d: %d cells, %.2fs\n", dom.id, int(bnd.cell_ids.size()), seconds_since(t0));
        }

        // [ a W        K^T S ]
        // [ -S K    S V S / a ]
        add_block(W, map1, map1, one1, one1, dom.alpha);
        add_block(V, map0, map0, sgn0, sgn0, 1.0 / dom.alpha);
        add_block(K, map0, map1, sgn0, one1, -1.0);
        {
            // K^T: the transposed dense matrix, or the H-matrix of K applied transposed (the
            // adjoint double layer K' is the same bilinear form, <K' t, v> = <t, K v>, so it
            // needs no second assembly)
            Assembled KT;
            if (!opt.hmatrix)
            {
                KT.dense = std::make_shared<Matrix<cplx>>(transpose(*K.dense));
            }
            else
            {
                KT.op = K.transposed;
            }
            add_block(KT, map1, map0, one1, sgn0, 1.0);
        }

        // incident field of this domain: rhs = -<u_inc, S mu> - <a dn_k u_inc, v>
        for (const auto& ex : excitations)
        {
            if (ex.domain != dom.id)
            {
                continue;
            }
            const Mesh& bm = *bnd.mesh;
            // P0 rows: cell integrals of u_inc; P1 rows: <a dn u_inc, v>
            const auto& tri = quad::triangle(8);
            const auto& g1 = quad::gauss_legendre(6);
            for (size_t c = 0; c < bm.num_cells(); ++c)
            {
                auto add = [&](auto tag) {
                    using C = decltype(tag);
                    const auto g = cell_geo<C>(bm, c);
                    const LocalBasis lb = local_basis(*q1, int(c));
                    BasisAt b;
                    auto point = [&](const Vec2& xi, double w) {
                        const PointGeo p = g.eval(xi);
                        eval_basis<C>(lb, xi, p, b);
                        const cplx uv = ex.u(p.x);
                        const CVec3 gr = ex.grad(p.x);
                        const cplx dn = gr[0] * p.n[0] + gr[1] * p.n[1] + gr[2] * p.n[2];
                        rhs[map0[c]] -= w * p.J * uv * sgn0[c];
                        for (int j = 0; j < lb.n; ++j)
                        {
                            rhs[map1[lb.dof[j]]] -= w * p.J * dom.alpha * dn * b.val[j];
                        }
                    };
                    if constexpr (C::type == CellType::Seg2)
                    {
                        for (size_t i = 0; i < g1.size(); ++i)
                        {
                            point(vec2(g1.x[i], 0), g1.w[i]);
                        }
                    }
                    else if constexpr (C::type == CellType::Tri3)
                    {
                        for (size_t i = 0; i < tri.size(); ++i)
                        {
                            point(tri.x[i], tri.w[i]);
                        }
                    }
                    else
                    {
                        const auto& sq = quad::square(5);
                        for (size_t i = 0; i < sq.size(); ++i)
                        {
                            point(sq.x[i], sq.w[i]);
                        }
                    }
                };
                if (bm.types[c] == CellType::Seg2)
                {
                    add(Seg2{});
                }
                else if (bm.types[c] == CellType::Tri3)
                {
                    add(Tri3{});
                }
                else
                {
                    add(Quad4{});
                }
            }
        }

        // floating / prescribed constant:  A_k(c 1, 0) - 1/2 (c 1, 0) moves to the left:
        // column = [ -a W 1 ; S (K 1 + 1/2 M 1) ]
        if (dom.floating_constant)
        {
            std::vector<cplx> ones(q1->ndofs, 1.0), W1(q1->ndofs), K1(q0->ndofs);
            W.op->apply(ones.data(), W1.data());
            K.op->apply(ones.data(), K1.data());
            const auto M = mass_matrix(*q0, *q1);
            std::vector<cplx> M1(q0->ndofs, 0.0);
            for (size_t t = 0; t < M.v.size(); ++t)
            {
                M1[M.r[t]] += M.v[t];
            }
            std::vector<cplx> col(N, 0.0);
            for (int i = 0; i < q1->ndofs; ++i)
            {
                col[map1[i]] += -dom.alpha * W1[i];
            }
            for (int i = 0; i < q0->ndofs; ++i)
            {
                col[map0[i]] += sgn0[i] * (K1[i] + 0.5 * M1[i]);
            }
            if (dom.constant)
            {
                for (int i = 0; i < N; ++i)
                {
                    rhs[i] -= col[i] * (*dom.constant);
                }
            }
            else
            {
                const int ci = n1 + n0 + const_index[d];
                // constraint row: -sum_c sign_c |c| lambda_c = flux
                std::vector<cplx> row(N, 0.0);
                for (int i = 0; i < q0->ndofs; ++i)
                {
                    row[map0[i]] = -sgn0[i] * cell_measure(*bnd.mesh, q0->parent_id[i]);
                }
                rhs[ci] = dom.flux;
                if (!opt.hmatrix)
                {
                    for (int i = 0; i < N; ++i)
                    {
                        A(i, ci) += col[i];
                        A(ci, i) += row[i];
                    }
                }
                else
                {
                    auto op = std::make_shared<LinearOperator<cplx>>();
                    op->rows = N;
                    op->cols = N;
                    op->apply = [col, row, ci, N](const cplx* x, cplx* y) {
                        cplx s = 0;
                        for (int i = 0; i < N; ++i)
                        {
                            y[i] = col[i] * x[ci];
                            s += row[i] * x[i];
                        }
                        y[ci] += s;
                    };
                    op->near_field = [col, row, ci, N] {
                        SparseEntries<cplx> e;
                        e.rows = e.cols = N;
                        for (int i = 0; i < N; ++i)
                        {
                            if (col[i] != 0.0)
                            {
                                e.add(i, ci, col[i]);
                            }
                            if (row[i] != 0.0)
                            {
                                e.add(ci, i, row[i]);
                            }
                        }
                        return e;
                    };
                    terms.push_back({1.0, op});
                }
            }
        }
    }
    res.assembly_seconds = seconds_since(t0);

    const auto t1 = clock::now();
    std::vector<cplx> x;
    if (!opt.hmatrix)
    {
        profile::Scope solve_scope("LU solve");
        const auto lu = lu_factor(std::move(A));
        x = lu.solve(std::span<const cplx>(rhs));
    }
    else
    {
        profile::Scope solve_scope("GMRES");
        auto op = sum<cplx>(terms);
        const OpPtr<cplx> preconditioner = near_field_preconditioner(*op, opt.preconditioner, opt.preconditioner_drop);
        const auto g = gmres(*op, rhs, x, opt.gopt, preconditioner.get());
        res.iterations = g.iterations;
        res.residual = g.residual;
        if (opt.verbose)
        {
            std::printf("  gmres: %d iterations, residual %.2e\n", g.iterations, g.residual);
        }
    }
    res.solve_seconds = seconds_since(t1);
    res.u.assign(x.begin(), x.begin() + n1);
    res.lambda.assign(x.begin() + n1, x.begin() + n1 + n0);
    for (size_t d = 0; d < domains.size(); ++d)
    {
        res.domain_ids.push_back(domains[d].id);
        if (domains[d].constant)
        {
            res.constants.push_back(*domains[d].constant);
        }
        else if (const_index[d] >= 0)
        {
            res.constants.push_back(x[n1 + n0 + const_index[d]]);
        }
        else
        {
            res.constants.push_back(0.0);
        }
    }
    return res;
}

namespace
{
// The Cauchy data of one domain on its own boundary mesh (normal pointing out of the domain)
struct LocalCauchyData
{
    size_t index = 0; // of the domain in `domains`
    DomainBoundary boundary;
    SpacePtr q1, q0;
    std::vector<cplx> u; // Dirichlet trace minus the domain's floating constant (P1)
    std::vector<cplx> t; // Neumann trace dn u (P0)
};

LocalCauchyData local_cauchy_data(const TransmissionResult& r, const Mesh& m,
                                  const std::vector<TransmissionDomain>& domains, int domain_id)
{
    LocalCauchyData c;
    while (c.index < domains.size() && domains[c.index].id != domain_id)
    {
        ++c.index;
    }
    MESH_BEM_CHECK(c.index < domains.size(), "unknown domain");
    const auto& dom = domains[c.index];
    c.boundary = domain_boundary(m, domain_id);
    c.q1 = make_space(c.boundary.mesh, SpaceKind::P1);
    c.q0 = make_space(c.boundary.mesh, SpaceKind::P0);
    std::vector<int> p1_of_node(m.num_nodes(), -1);
    for (int i = 0; i < r.p1->ndofs; ++i)
    {
        p1_of_node[r.p1->parent_id[i]] = i;
    }
    // local Cauchy data: u - c, dn_k u = sign * lambda / alpha
    c.u.resize(c.q1->ndofs);
    c.t.resize(c.q0->ndofs);
    for (int i = 0; i < c.q1->ndofs; ++i)
    {
        c.u[i] = r.u[p1_of_node[c.q1->parent_id[i]]] - r.constants[c.index];
    }
    for (int i = 0; i < c.q0->ndofs; ++i)
    {
        const int k = c.q0->parent_id[i];
        c.t[i] = double(c.boundary.sign[k]) * r.lambda[c.boundary.cell_ids[k]] / dom.alpha;
    }
    return c;
}
} // namespace

std::vector<cplx> evaluate_in_domain(const TransmissionResult& r, MeshPtr mesh,
                                     const std::vector<TransmissionDomain>& domains,
                                     const std::vector<Excitation>& excitations, int domain_id,
                                     const std::vector<Vec3>& points)
{
    const LocalCauchyData c = local_cauchy_data(r, *mesh, domains, domain_id);
    const auto& dom = domains[c.index];
    // representation formula u = S(dn u) - D(u), both potentials in one fast evaluation
    const auto potentials = evaluate_vector_potentials(
        dom.k == 0.0 ? KernelKind::Laplace : KernelKind::Helmholtz, dom.k,
        {{FieldPotential::SingleLayer, c.q0.get(), &c.t}, {FieldPotential::DoubleLayer, c.q1.get(), &c.u}}, points);
    std::vector<cplx> out(points.size());
    for (size_t i = 0; i < points.size(); ++i)
    {
        out[i] = potentials[0][i][0] - potentials[1][i][0] + r.constants[c.index];
        for (const auto& ex : excitations)
        {
            if (ex.domain == domain_id)
            {
                out[i] += ex.u(points[i]);
            }
        }
    }
    return out;
}

std::vector<CVec3> evaluate_gradient_in_domain(const TransmissionResult& r, MeshPtr mesh,
                                               const std::vector<TransmissionDomain>& domains,
                                               const std::vector<Excitation>& excitations, int domain_id,
                                               const std::vector<Vec3>& points)
{
    MESH_BEM_CHECK(mesh->dim == 2, "evaluate_gradient_in_domain: 2D only");
    const LocalCauchyData c = local_cauchy_data(r, *mesh, domains, domain_id);
    const auto& dom = domains[c.index];
    const Mesh& bm = *c.boundary.mesh;
    // du/ds per segment along t = (-n_y, n_x), which is the direction node 0 -> node 1
    std::vector<int> q1_of_node(bm.num_nodes(), -1);
    for (int i = 0; i < c.q1->ndofs; ++i)
    {
        q1_of_node[c.q1->parent_id[i]] = i;
    }
    std::vector<cplx> du_ds(c.q0->ndofs);
    for (int i = 0; i < c.q0->ndofs; ++i)
    {
        const auto& v = bm.cells[c.q0->parent_id[i]];
        const double length = norm(bm.nodes[v[1]] - bm.nodes[v[0]]);
        du_ds[i] = (c.u[q1_of_node[v[1]]] - c.u[q1_of_node[v[0]]]) / length;
    }
    // grad u = grad S(dn u) - grad D(u),  grad D(u) = R grad S(du/ds) + k^2 S(u n)
    using K = FieldPotential;
    const auto potentials =
        evaluate_vector_potentials(dom.k == 0.0 ? KernelKind::Laplace : KernelKind::Helmholtz, dom.k,
                                   {{K::GradientSingleLayer, c.q0.get(), &c.t},
                                    {K::GradientSingleLayer, c.q0.get(), &du_ds},
                                    {K::NormalSingleLayer, c.q1.get(), &c.u}},
                                   points);
    const cplx k2 = dom.k * dom.k;
    std::vector<CVec3> out(points.size(), CVec3{});
    for (size_t i = 0; i < points.size(); ++i)
    {
        const CVec3& grad_s = potentials[0][i];
        const CVec3& grad_s_tangential = potentials[1][i];
        const CVec3& normal_s = potentials[2][i];
        // R v = (v_y, -v_x)
        out[i][0] = grad_s[0] - (grad_s_tangential[1] + k2 * normal_s[0]);
        out[i][1] = grad_s[1] - (-grad_s_tangential[0] + k2 * normal_s[1]);
        for (const auto& ex : excitations)
        {
            if (ex.domain == domain_id && ex.grad)
            {
                const CVec3 g = ex.grad(points[i]);
                out[i][0] += g[0];
                out[i][1] += g[1];
            }
        }
    }
    return out;
}

Fields trace_fields(const TransmissionResult& r, const std::string& u_name, const std::string& flux_name)
{
    const Mesh& m = *r.p1->mesh;
    std::vector<cplx> un(m.num_nodes(), 0.0), lc(m.num_cells(), 0.0);
    for (int i = 0; i < r.p1->ndofs; ++i)
    {
        un[r.p1->parent_id[i]] = r.u[i];
    }
    for (int i = 0; i < r.p0->ndofs; ++i)
    {
        lc[r.p0->parent_id[i]] = r.lambda[i];
    }
    return {Field::node(u_name, un), Field::cell(flux_name, lc)};
}

} // namespace mesh_tools::bem

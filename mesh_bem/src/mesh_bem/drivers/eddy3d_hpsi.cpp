// The H-psi driver (see eddy3d_hpsi.hpp for the equations): the same steps as
// mesh_bem/drivers/eddy3d_hpsi.py. eddy3d_hpsi() at the bottom reads top to bottom:
//
//   1. surfaces and spaces     the conductor surfaces (normals into the air), P1 / P0 / RWG, T, D
//   2. sources                 the prescribed part, and one unit current per voltage-driven wire
//   3. topology                cohomology and the inside / outside classification of the loops:
//                              the current fields Z_a of the handles
//   4. the system              a) the air (psi)  b) each conductor  c) the handle currents
//                              d) everything as one operator, the right-hand side of a source
//   5. solve                   dense LU, Schur complement (impedance conductors only) or GMRES
//   6. wires                   circuit equations of the voltage-driven wires, superposition
//   7. traces                  h = h_s - T psi + sum_a I_a Z_a, then the formulation-neutral rest
//
// Unknowns: x = [e_1 ... e_C | psi | I_1 ... I_G] (n x E per conductor as RWG coefficients, the
// air potential at the P1 nodes, the handle currents). The helpers above it are self-contained
// pieces of math.
#include "eddy3d_hpsi.hpp"

#include <mesh_bem/api/operators.hpp>
#include <mesh_bem/assembly/potential.hpp>
#include <mesh_bem/core/profile.hpp>
#include <mesh_bem/kernel/kernels.hpp>
#include <mesh_bem/quadrature/rules.hpp>
#include <mesh_bem/topology/cohomology.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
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

std::vector<cplx> apply(const LinearOperator<cplx>& A, const cplx* x)
{
    std::vector<cplx> y(A.rows);
    A.apply(x, y.data());
    return y;
}

// W = sum_d C_d^T V0 C_d with C_d the components of the cell-constant surface curls of the P1 hat
// functions (surface_curl_matrices): V0 integrates indicator functions, so
// <curl phi_i, V curl phi_j> = sum_d (C_d^T V0 C_d)_ij. On the H-matrix path the P0 near field
// covers exactly the close cell pairs, and each pair needs one kernel integral, not nine.
OpPtr<cplx> laplace_hypersingular_from_single_layer(const Space& p1, const Space& p0, OpPtr<cplx> V0)
{
    const auto C = surface_curl_matrices(p1, p0);
    std::vector<std::pair<cplx, OpPtr<cplx>>> terms;
    for (int d = 0; d < 3; ++d)
    {
        terms.push_back({1.0, product<cplx>(transpose(sparse(C[d])), product<cplx>(V0, sparse(C[d])))});
    }
    return sum<cplx>(terms);
}

// W + alpha sum_c m_c m_c^T: removes the constant null space of psi, one constant per connected
// surface c (the rows of W sum to zero on each); m_c: the integrals of the P1 functions on c.
// alpha: the size of the diagonal of W. Its near field is its diagonal (keeps the near-field
// matrix regular).
OpPtr<cplx> mean_value_stabilised(OpPtr<cplx> W, const Space& p1, const Space& p0, const Topology& topo)
{
    const int nv = p1.ndofs, ncomp = topo.num_components;
    std::vector<cplx> m(nv, 0.0); // integrals of the P1 hat functions
    std::vector<int> comp(nv, 0); // connected surface of each P1 dof
    const auto M01 = mass_matrix(p0, p1);
    for (size_t t = 0; t < M01.v.size(); ++t)
    {
        m[M01.c[t]] += M01.v[t];
        comp[M01.c[t]] = topo.component[p0.cells[M01.r[t]]];
    }
    double scale = 0, mm = 0;
    std::vector<cplx> ei(nv, 0.0), wi(nv);
    for (int i = 0; i < std::min(nv, 8); ++i)
    {
        ei[i] = 1.0;
        W->apply(ei.data(), wi.data());
        scale = std::max(scale, std::abs(wi[i]));
        ei[i] = 0.0;
    }
    for (auto v : m)
    {
        mm += std::norm(v);
    }
    const double alpha = scale / mm * nv;
    auto stab = std::make_shared<LinearOperator<cplx>>();
    stab->rows = stab->cols = nv;
    stab->near_field = [m, alpha, nv] {
        SparseEntries<cplx> e;
        e.rows = e.cols = nv;
        for (int i = 0; i < nv; ++i)
        {
            e.add(i, i, alpha * m[i] * m[i]);
        }
        return e;
    };
    stab->dense = [m, comp, alpha, nv] {
        Matrix<cplx> M(nv, nv);
        for (int j = 0; j < nv; ++j)
        {
            for (int i = 0; i < nv; ++i)
            {
                M(i, j) = comp[i] == comp[j] ? alpha * m[i] * m[j] : cplx(0.0);
            }
        }
        return M;
    };
    stab->apply = [m, comp, alpha, nv, ncomp](const cplx* x, cplx* y) {
        std::vector<cplx> s(ncomp, 0.0);
        for (int i = 0; i < nv; ++i)
        {
            s[comp[i]] += m[i] * x[i];
        }
        for (int i = 0; i < nv; ++i)
        {
            y[i] = alpha * m[i] * s[comp[i]];
        }
    };
    return sum<cplx>({{1.0, W}, {1.0, stab}});
}

// the nonzero entries of a (small, dense) coupling block as a sparse operator: they stay in the
// near field of the system (and so in the GMRES preconditioner)
OpPtr<cplx> sparse_from_dense(const Matrix<cplx>& A, int row0, int rows, int col0, int cols)
{
    std::vector<int> r, c;
    std::vector<cplx> v;
    for (int j = 0; j < cols; ++j)
    {
        for (int i = 0; i < rows; ++i)
        {
            if (A(row0 + i, col0 + j) != 0.0)
            {
                r.push_back(i), c.push_back(j), v.push_back(A(row0 + i, col0 + j));
            }
        }
    }
    return sparse_operator<cplx>(
        std::make_shared<SparseMatrix<cplx>>(SparseMatrix<cplx>::from_triplets(rows, cols, r, c, v)));
}

// Quadrature points x_p and weights dl_p of the Faraday loop of handle a: its outside-bounding
// combination of the (pushed) generators, points graded towards both ends of every segment (the
// potentials of the surface vary on the scale of the offset near the mesh vertices).
void faraday_loop_quadrature(const std::vector<std::vector<Vec3>>& pushed, const std::vector<int>& combination,
                             std::vector<Vec3>& pts, std::vector<Vec3>& dls)
{
    const auto& gg = quad::graded_gauss(5, 6, 0.2);
    for (size_t j = 0; j < pushed.size(); ++j)
    {
        const int coeff = combination[j];
        if (!coeff)
        {
            continue;
        }
        const auto& poly = pushed[j];
        for (size_t k = 0; k < poly.size(); ++k)
        {
            const Vec3 a = poly[k], b = poly[(k + 1) % poly.size()];
            for (int half = 0; half < 2; ++half)
            {
                for (size_t q = 0; q < gg.size(); ++q)
                {
                    const double t = half ? 1.0 - 0.5 * gg.x[q] : 0.5 * gg.x[q];
                    pts.push_back(a + t * (b - a));
                    dls.push_back((0.5 * gg.w[q] * coeff) * (b - a));
                }
            }
        }
    }
}

// mu0 times the circulation of A (curl A = H, no mu0) around a closed polygon: the flux through it
cplx polygon_flux(const FieldFn& A, const std::vector<Vec3>& pts, double mu0)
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

// Dense solve when every conductor has the impedance condition: their rows are
// M_c e_c + A_c,psi psi + A_c,I I = b_c with the sparse mass matrix M_c, so e is eliminated exactly
// (Schur complement), e_c = M_c^{-1} (b_c - A_c,psi psi - A_c,I I), and the dense LU keeps only
// psi and the handle currents.
std::vector<cplx> solve_impedance_schur(const std::vector<std::vector<OpPtr<cplx>>>& blocks, const Matrix<cplx>& Icols,
                                        const Matrix<cplx>& Irows, const std::vector<int>& offset,
                                        const std::vector<int>& size, int nv, int G, const std::vector<cplx>& rhs)
{
    profile::Scope solve_scope("SIBC: eliminate e + LU");
    const size_t ncond = size.size(), air = ncond;
    const int ne = std::accumulate(size.begin(), size.end(), 0), nr = nv + G; // reduced unknowns [psi | I]
    // e = e0 + e_of [psi; I]
    std::vector<cplx> e0(ne, 0.0);
    Matrix<cplx> e_of(ne, nr);
    for (size_t c = 0; c < ncond; ++c)
    {
        const int n = size[c], off = offset[c];
        const OpPtr<cplx> solve_mass = near_field_preconditioner(*blocks[c][c], "lu", 0.0);
        const Matrix<cplx> A_e_psi = to_dense(*blocks[c][air]);
        std::vector<cplx> b(rhs.begin() + off, rhs.begin() + off + n), sol(n);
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
        const Matrix<cplx> part = to_dense(*blocks[air][c]);
        for (int j = 0; j < part.cols; ++j)
        {
            for (int i = 0; i < nv; ++i)
            {
                A_psi_e(i, offset[c] + j) = part(i, j);
            }
        }
    }
    const Matrix<cplx> A_psi_psi = to_dense(*blocks[air][air]);
    const Matrix<cplx> coupled = matmul(A_psi_e, e_of); // nv x nr
    std::vector<cplx> coupled0(nv);
    gemv(A_psi_e, e0.data(), coupled0.data());
    Matrix<cplx> reduced(nr, nr);
    std::vector<cplx> reduced_rhs(nr);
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
    const std::vector<cplx> y = lu_factor(std::move(reduced)).solve(std::span<const cplx>(reduced_rhs));
    std::vector<cplx> x(ne + nr, 0.0);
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

} // namespace

EddySolution eddy3d_hpsi(const Mesh& in, const EddyScene& scene_in, const HPsiOptions& opt)
{
    MESH_BEM_CHECK(in.dim == 3, "eddy3d_hpsi needs a 3D surface mesh");
    EddyScene scene = scene_in;
    if (!scene.source && !scene.source_spec.empty())
    {
        scene.source = scene.source_spec.field();
        scene.source_potential = scene.source_spec.potential();
    }
    const bool any_driven = std::any_of(scene.conductors.begin(), scene.conductors.end(),
                                        [](const Conductor3D& c) { return c.driven; });
    MESH_BEM_CHECK(bool(scene.source) || any_driven, "eddy3d_hpsi needs a source field or a driven conductor");
    profile::Scope scope("eddy3d");
    const auto t0 = clock::now();
    const double w = 2 * pi * scene.frequency, mu0 = scene.mu0;
    const cplx iwmu0(0, w * mu0);
    const SolverOptions& so = opt.solver;
    const Compression compression = so.hmatrix ? Compression::hmat(so.hopt) : Compression::dense();
    EddySolution r;
    r.omega = w;
    r.mu0 = mu0;

    // 1. surfaces and spaces: the conductor boundaries as one mesh (same node numbers), normals
    //    into the air -------------------------------------------------------------------------------
    auto surf = std::make_shared<Mesh>();
    surf->dim = 3;
    surf->nodes = in.nodes;
    const size_t ncond = scene.conductors.size(), air = ncond; // block index of the air (psi)
    std::vector<std::vector<int>> cells_of(ncond);
    for (size_t c = 0; c < ncond; ++c)
    {
        const DomainBoundary b = domain_boundary(in, scene.conductors[c].domain);
        MESH_BEM_CHECK(!b.cell_ids.empty(), "conductor domain without boundary cells");
        for (size_t k = 0; k < b.mesh->num_cells(); ++k)
        {
            MESH_BEM_CHECK(b.mesh->dom_plus[k] == scene.air_domain,
                           "every conductor must be surrounded by air (touching conductors are not supported yet)");
            cells_of[c].push_back(int(surf->num_cells()));
            surf->add_cell(b.mesh->types[k], b.mesh->cells[k], scene.conductors[c].domain, scene.air_domain);
        }
    }
    r.surface = surf;
    const auto topo = std::make_shared<Topology>(build_topology(*surf));
    MESH_BEM_CHECK(topo->boundary_edges.empty(), "conductor surfaces must be closed");
    r.p1 = make_space(surf, SpaceKind::P1, {}, topo);
    r.p0 = make_space(surf, SpaceKind::P0, {}, topo);
    const int nv = r.p1->ndofs;
    int ne = 0;
    std::vector<int> size(ncond);
    std::vector<OpPtr<cplx>> T(ncond), D(ncond), Tw(ncond);
    for (size_t c = 0; c < ncond; ++c)
    {
        r.rwg.push_back(make_space(surf, SpaceKind::RWG, cells_of[c], topo));
        r.rwg_offset.push_back(ne);
        size[c] = r.rwg[c]->ndofs;
        ne += size[c];
        T[c] = sparse(gradient_matrix(*r.p1, *r.rwg[c]));               // P1 -> edge circulations
        D[c] = sparse(divergence_matrix(*r.rwg[c], *r.p0));             // RWG -> P0
        Tw[c] = sparse(mass_matrix(*r.rwg[c], *r.rwg[c], /*twisted=*/true)); // <f_i, f_j x n>
    }
    const std::vector<int> offset = r.rwg_offset; // first dof of each conductor in the concatenated e / h

    // 2. sources: the prescribed part, and one unit-current source per voltage-driven wire
    //    (superposition, step 6) ----------------------------------------------------------------------
    struct SourcePart
    {
        FieldFn H, A;
    };
    const auto& wires = scene.source_spec.wires;
    std::vector<size_t> vdriven;
    for (size_t i = 0; i < wires.size(); ++i)
    {
        if (wires[i].voltage_driven)
        {
            vdriven.push_back(i);
        }
    }
    std::vector<SourcePart> parts;
    if (vdriven.empty())
    {
        parts.push_back({scene.source, scene.source_potential});
    }
    else
    {
        SourceSpec fixed = scene.source_spec;
        std::erase_if(fixed.wires, [](const WireSpec& wr) { return wr.voltage_driven; });
        parts.push_back({fixed.field(), fixed.potential()});
        for (size_t v : vdriven)
        {
            parts.push_back({polygon_coil_field(wires[v].points, 1.0), polygon_coil_potential(wires[v].points, 1.0)});
        }
    }
    // the source data of a part: edge circulations h_s (per RWG dof), normal components q_s (P0)
    auto source_data = [&](const FieldFn& field, std::vector<cplx>& hs, std::vector<cplx>& qs) {
        const BatchFieldFn H = batch(field ? field : FieldFn([](const Vec3&) { return CVec3{}; }));
        hs.assign(ne, 0.0);
        for (size_t c = 0; c < ncond; ++c)
        {
            const auto h = edge_circulations(*r.rwg[c], H);
            std::copy(h.begin(), h.end(), hs.begin() + offset[c]);
        }
        qs = normal_components(*r.p0, H);
    };

    // 3. topology: cohomology (connectivity) and the inside / outside classification of its loops
    //    (geometry); Z_a, the current field of handle a on the RWG dofs ---------------------------------
    SurfaceCohomology coh;
    LoopClassification loops;
    {
        profile::Scope s("cohomology");
        coh = surface_cohomology(*surf, *topo);
        loops = classify_loops(*surf, *topo, coh);
    }
    const int G = coh.genus, nmain = ne + nv, N = nmain + G;
    r.genus = G;
    r.unknowns = N;
    std::vector<std::vector<cplx>> Z(G, std::vector<cplx>(ne, 0.0));
    for (int a = 0; a < G; ++a)
    {
        for (size_t c = 0; c < ncond; ++c)
        {
            for (int i = 0; i < size[c]; ++i)
            {
                Z[a][offset[c] + i] = loops.current_fields[a].value[r.rwg[c]->parent_id[i]];
            }
        }
    }

    // 4a. the air: W psi + B q with the stabilisation of the constants; B = (1/2 M01 + K)^T : P0 -> P1
    //     (K applied transposed: the adjoint double layer is the same bilinear form) ----------------------
    std::vector<std::vector<OpPtr<cplx>>> blocks(ncond + 1, std::vector<OpPtr<cplx>>(ncond + 1));
    const bool triangles =
        std::all_of(surf->types.begin(), surf->types.end(), [](CellType t) { return t == CellType::Tri3; });
    OpPtr<cplx> W;
    if (so.hmatrix && triangles)
    {
        const auto V0 = assemble(OperatorKind::SingleLayer, r.p0, r.p0, 0.0, compression, so.quad);
        W = laplace_hypersingular_from_single_layer(*r.p1, *r.p0, V0);
    }
    else
    {
        W = assemble(OperatorKind::Hypersingular, r.p1, r.p1, 0.0, compression, so.quad);
    }
    const auto K = assemble(OperatorKind::DoubleLayer, r.p0, r.p1, 0.0, compression, so.quad);
    const auto B = transpose(sum<cplx>({{0.5, sparse(mass_matrix(*r.p0, *r.p1))}, {1.0, K}}));
    blocks[air][air] = mean_value_stabilised(W, *r.p1, *r.p0, *topo);

    // 4b. the conductors: Calderon identity  E_c e_c - i w mu_c (1/2 Tw + M_c) T psi = rhs,  or the
    //     impedance condition  M e_c + Z_s Tw T psi = rhs;  rhs_c = rhs_op[c] h_s,c; the handle
    //     currents enter like -h through their fields Z_a (columns Icols) ---------------------------------
    std::vector<OpPtr<cplx>> rhs_op(ncond);
    Matrix<cplx> Icols(N, G), Irows(G, N); // dense couplings of the handle currents
    for (size_t c = 0; c < ncond; ++c)
    {
        const auto& cd = scene.conductors[c];
        const double mu = mu0 * cd.mu_r;
        if (cd.impedance_bc)
        {
            // E_t = Z_s n x H, Z_s = sqrt(i w mu / sigma): e = -Z_s H_t, Galerkin on RWG: M e = Z_s Tw h
            const cplx Zs = std::sqrt(cplx(0, w * mu / cd.sigma));
            blocks[c][c] = sparse(mass_matrix(*r.rwg[c], *r.rwg[c]));
            blocks[c][air] = sum<cplx>({{Zs, product<cplx>(Tw[c], T[c])}});
            rhs_op[c] = sum<cplx>({{Zs, Tw[c]}});
        }
        else
        {
            const cplx k = wavenumber_from_k2(cplx(0, -w * mu * cd.sigma));
            const auto E = assemble(OperatorKind::MaxwellEFIE, r.rwg[c], r.rwg[c], k, compression, so.quad);
            const auto Mc = assemble(OperatorKind::MaxwellMFIE, r.rwg[c], r.rwg[c], k, compression, so.quad);
            const auto Ac = sum<cplx>({{0.5, Tw[c]}, {1.0, Mc}}); // the factor of j = i w mu h
            const cplx iwmu(0, w * mu);
            blocks[c][c] = E;
            blocks[c][air] = sum<cplx>({{-iwmu, product<cplx>(Ac, T[c])}});
            rhs_op[c] = sum<cplx>({{-iwmu, Ac}});
        }
        for (int a = 0; a < G; ++a) // h contains + I_a Z_a: the column is -(rhs_op Z_a)
        {
            const auto col = apply(*rhs_op[c], Z[a].data() + offset[c]);
            for (int i = 0; i < size[c]; ++i)
            {
                Icols(offset[c] + i, a) -= col[i];
            }
        }
        // the air rows: q = H_s.n + i / (w mu0) div e
        blocks[air][c] = sum<cplx>({{cplx(0, 1.0 / (w * mu0)), product<cplx>(B, D[c])}});
        if (so.verbose)
        {
            std::printf("  conductor %d: %d RWG dofs%s, %.2fs\n", cd.domain, size[c],
                        cd.impedance_bc ? ", impedance condition" : "", seconds_since(t0));
        }
    }

    // 4c. the handle currents: their psi columns through the vector single layer
    //     (W psi = T^T V (T psi - sum_a I_a Z_a)), one row per handle from Faraday's law along its
    //     outside-bounding loop pushed into the air:
    //       -sum_loop o_e e_e - F_curl e + i w mu0 (F_sl g + oint A_s) = 0,   g = -h,
    //     or the prescribed current of a driven ring --------------------------------------------------------
    std::vector<std::vector<cplx>> faraday_hs(G, std::vector<cplx>(ne, 0.0)); // per row: coefficients of h_s
    std::vector<std::vector<Vec3>> faraday_pts(G), faraday_dls(G);            // per row: the loop quadrature
    std::vector<cplx> drive(G, cplx(NAN, NAN));                               // prescribed handle currents
    r.loop_axes.assign(G, Vec3{});
    r.loop_conductor.assign(G, -1);
    if (G)
    {
        // all RWG dofs in one space, and the position of each of its dofs in the concatenated e / h
        std::vector<int> all_cells, pos_of_edge(topo->edges.size(), -1), conductor_of_edge(topo->edges.size(), -1);
        for (size_t c = 0; c < ncond; ++c)
        {
            all_cells.insert(all_cells.end(), cells_of[c].begin(), cells_of[c].end());
            for (int i = 0; i < size[c]; ++i)
            {
                pos_of_edge[r.rwg[c]->parent_id[i]] = offset[c] + i;
                conductor_of_edge[r.rwg[c]->parent_id[i]] = int(c);
            }
        }
        const auto R = make_space(surf, SpaceKind::RWG, all_cells, topo);
        std::vector<int> pos(R->ndofs), all(R->ndofs);
        std::iota(all.begin(), all.end(), 0);
        for (int i = 0; i < R->ndofs; ++i)
        {
            pos[i] = pos_of_edge[R->parent_id[i]];
        }
        std::vector<int> p1_of_node(surf->num_nodes(), -1);
        for (int i = 0; i < nv; ++i)
        {
            p1_of_node[r.p1->parent_id[i]] = i;
        }
        auto n0 = [&](int k) { return ne + p1_of_node[topo->edges[R->parent_id[k]][0]]; }; // psi index of the edge's nodes
        auto n1 = [&](int k) { return ne + p1_of_node[topo->edges[R->parent_id[k]][1]]; };

        // psi columns: -T^T V Z_a, only the columns of V on the support of Z_a evaluated
        OperatorSpec vs;
        vs.op = OperatorKind::VectorSingleLayer;
        vs.quad = so.quad;
        const auto V = make_complex_operator(vs, R, R);
        for (int a = 0; a < G; ++a)
        {
            std::vector<int> support;
            std::vector<cplx> za;
            for (int k = 0; k < R->ndofs; ++k)
            {
                if (Z[a][pos[k]] != 0.0)
                {
                    support.push_back(k), za.push_back(Z[a][pos[k]]);
                }
            }
            Matrix<cplx> blk(R->ndofs, int(support.size()));
            V->block(all, support, blk.data.data());
            std::vector<cplx> vz(R->ndofs, 0.0);
            gemv(blk, za.data(), vz.data());
            for (int k = 0; k < R->ndofs; ++k)
            {
                Icols(n1(k), a) -= vz[k];
                Icols(n0(k), a) += vz[k];
            }
        }

        // Faraday rows
        const auto pushed = pushed_loops(*surf, coh.generators, opt.loop_offset);
        for (int a = 0; a < G; ++a)
        {
            faraday_loop_quadrature(pushed, loops.outside_bounding[a], faraday_pts[a], faraday_dls[a]);
            const auto F = rwg_line_functionals(*R, faraday_pts[a], faraday_dls[a]);
            const Cochain& chain = loops.outside_chains[a];
            for (int k = 0; k < R->ndofs; ++k)
            {
                Irows(a, pos[k]) += -chain.value[R->parent_id[k]] - F.curl[k]; // -oint E.dl
                Irows(a, n1(k)) += iwmu0 * F.sl[k];                            // g = -h_s + T psi - sum I Z
                Irows(a, n0(k)) -= iwmu0 * F.sl[k];
                for (int b = 0; b < G; ++b)
                {
                    Irows(a, nmain + b) -= iwmu0 * F.sl[k] * Z[b][pos[k]];
                }
                faraday_hs[a][pos[k]] += iwmu0 * F.sl[k];
            }
            // orientation: a positive I_a circulates counter-clockwise about loop_axes[a] (along
            // the outside-bounding loop; test eddy3d_loop_current_orientation)
            Vec3 area{};
            for (size_t e = 0; e < chain.value.size(); ++e)
            {
                if (chain.value[e] != 0)
                {
                    const auto& ed = topo->edges[e];
                    area += (0.5 * chain.value[e]) * cross(surf->nodes[ed[0]], surf->nodes[ed[1]]);
                    r.loop_conductor[a] = conductor_of_edge[e];
                }
            }
            r.loop_axes[a] = normalized(area);
        }
    }
    for (size_t c = 0; c < ncond; ++c) // driven rings: the row of their handle becomes I_a = s current
    {
        const auto& cd = scene.conductors[c];
        if (!cd.driven)
        {
            continue;
        }
        std::vector<int> handles;
        for (int a = 0; a < G; ++a)
        {
            if (r.loop_conductor[a] == int(c))
            {
                handles.push_back(a);
            }
        }
        MESH_BEM_CHECK(handles.size() == 1, "a driven conductor must have exactly one hole (genus 1), domain " +
                                                std::to_string(cd.domain) + " has " + std::to_string(handles.size()));
        const int a = handles[0];
        for (int i = 0; i < N; ++i)
        {
            Irows(a, i) = 0.0;
        }
        Irows(a, nmain + a) = 1.0;
        drive[a] = (dot(r.loop_axes[a], cd.axis) >= 0 ? 1.0 : -1.0) * cd.current;
    }

    // 4d. the whole system, and the right-hand side of a source part ------------------------------------
    OpPtr<cplx> system = block_operator<cplx>(blocks);
    if (G)
    {
        system = block_operator<cplx>({{system, sparse_from_dense(Icols, 0, nmain, 0, G)},
                                       {sparse_from_dense(Irows, 0, G, 0, nmain),
                                        sparse_from_dense(Irows, 0, G, nmain, G)}});
    }
    // `prescribed`: with the currents of the driven rings (only the first part carries them)
    auto rhs_for = [&](const std::vector<cplx>& hs, const std::vector<cplx>& qs, const FieldFn& A, bool prescribed) {
        std::vector<cplx> b(N, 0.0);
        for (size_t c = 0; c < ncond; ++c)
        {
            rhs_op[c]->apply(hs.data() + offset[c], b.data() + offset[c]);
        }
        const auto Bq = apply(*B, qs.data());
        for (int i = 0; i < nv; ++i)
        {
            b[ne + i] = -Bq[i];
        }
        for (int a = 0; a < G; ++a)
        {
            if (!std::isnan(drive[a].real()))
            {
                b[nmain + a] = prescribed ? drive[a] : 0.0;
                continue;
            }
            cplx v = std::inner_product(faraday_hs[a].begin(), faraday_hs[a].end(), hs.begin(), cplx(0));
            if (!faraday_pts[a].empty())
            {
                MESH_BEM_CHECK(bool(A), "conductors with holes need the vector potential of the source "
                                        "(EddyScene::source_potential or source_spec)");
                cplx flux = 0;
                for (size_t q = 0; q < faraday_pts[a].size(); ++q)
                {
                    const CVec3 As = A(faraday_pts[a][q]);
                    const Vec3& dl = faraday_dls[a][q];
                    flux += As[0] * dl[0] + As[1] * dl[1] + As[2] * dl[2];
                }
                v -= iwmu0 * flux;
            }
            b[nmain + a] = v;
        }
        return b;
    };
    std::vector<std::vector<cplx>> hs(parts.size()), qs(parts.size()), rhs;
    for (size_t k = 0; k < parts.size(); ++k)
    {
        source_data(parts[k].H, hs[k], qs[k]);
        rhs.push_back(rhs_for(hs[k], qs[k], parts[k].A, k == 0));
    }
    r.assembly_seconds = seconds_since(t0);

    // 5. solve (one right-hand side per source part): Schur complement (dense, impedance conductors
    //    only), dense LU (factored once) or GMRES with the near-field preconditioner --------------------
    const auto t1 = clock::now();
    std::vector<std::vector<cplx>> xs;
    const bool all_impedance = std::all_of(scene.conductors.begin(), scene.conductors.end(),
                                           [](const Conductor3D& cd) { return cd.impedance_bc; });
    if (!so.hmatrix && all_impedance)
    {
        for (const auto& b : rhs)
        {
            xs.push_back(solve_impedance_schur(blocks, Icols, Irows, offset, size, nv, G, b));
        }
    }
    else if (!so.hmatrix)
    {
        profile::Scope s("densify + LU");
        const auto lu = lu_factor(to_dense(*system));
        for (const auto& b : rhs)
        {
            xs.push_back(lu.solve(std::span<const cplx>(b)));
        }
    }
    else
    {
        profile::Scope s("GMRES");
        const auto P = near_field_preconditioner(*system, so.preconditioner, so.preconditioner_drop);
        for (const auto& b : rhs)
        {
            std::vector<cplx> x;
            const auto g = gmres(*system, b, x, so.gopt, P.get());
            r.iterations = std::max(r.iterations, g.iterations);
            if (so.verbose)
            {
                std::printf("  gmres: %d iterations, residual %.2e\n", g.iterations, g.residual);
            }
            xs.push_back(std::move(x));
        }
    }
    r.solve_seconds = seconds_since(t1);

    // the traces of a solution x for the source data hs, qs: h = h_s - T psi + sum_a I_a Z_a
    auto with_traces = [&](EddySolution s, const std::vector<cplx>& x, const std::vector<cplx>& hs_,
                           const std::vector<cplx>& qs_) {
        s.e.assign(x.begin(), x.begin() + ne);
        s.psi.assign(x.begin() + ne, x.begin() + nmain);
        s.loop_currents.assign(x.begin() + nmain, x.end());
        s.hs = hs_;
        s.h = hs_;
        for (size_t c = 0; c < ncond; ++c)
        {
            const auto Tpsi = apply(*T[c], s.psi.data());
            for (int i = 0; i < size[c]; ++i)
            {
                s.h[offset[c] + i] -= Tpsi[i];
            }
        }
        for (int a = 0; a < G; ++a)
        {
            for (int i = 0; i < ne; ++i)
            {
                s.h[i] += s.loop_currents[a] * Z[a][i];
            }
        }
        s.q = normal_trace(s, qs_);
        return s;
    };

    // 6. wires: the circuit equations of the voltage-driven ones,
    //    V_v = R_v I_v + i w (Phi_ext,v + sum_u L_vu I_u + Phi_reaction,v),
    //    the solution is the superposition of the parts with the solved currents ---------------------------
    const auto L = wire_inductance(wires, mu0);
    const FieldFn A_external = [&] {
        SourceSpec external = scene.source_spec; // uniform field and circular coils
        external.wires.clear();
        return external.potential();
    }();
    EddyScene no_source = scene; // the reaction part of the flux through a wire
    no_source.source_potential = nullptr;
    auto reaction_flux = [&](const EddySolution& s, size_t v) {
        return coil_signal(s, no_source, wires[v].points).flux_reaction;
    };
    std::vector<cplx> current(wires.size());
    for (size_t i = 0; i < wires.size(); ++i)
    {
        current[i] = wires[i].current;
    }
    std::vector<cplx> x = xs[0], hs_total = hs[0], qs_total = qs[0];
    if (!vdriven.empty())
    {
        const size_t nvd = vdriven.size();
        std::vector<EddySolution> part_solution;
        for (size_t k = 0; k < parts.size(); ++k)
        {
            part_solution.push_back(with_traces(r, xs[k], hs[k], qs[k]));
        }
        Matrix<cplx> Zc(static_cast<int>(nvd), static_cast<int>(nvd));
        std::vector<cplx> bc(nvd);
        for (size_t i = 0; i < nvd; ++i)
        {
            const size_t v = vdriven[i];
            cplx F0 = polygon_flux(A_external, wires[v].points, mu0) + reaction_flux(part_solution[0], v);
            for (size_t u = 0; u < wires.size(); ++u)
            {
                if (!wires[u].voltage_driven)
                {
                    F0 += L[v][u] * wires[u].current;
                }
            }
            bc[i] = wires[v].voltage - cplx(0, w) * F0;
            for (size_t j = 0; j < nvd; ++j)
            {
                const cplx F = L[v][vdriven[j]] + reaction_flux(part_solution[j + 1], v);
                Zc(int(i), int(j)) = cplx(0, w) * F + (i == j ? wires[v].resistance : 0.0);
            }
        }
        const auto I = lu_factor(std::move(Zc)).solve(std::span<const cplx>(bc));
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

    // 7. the traces, then the formulation-neutral rest (losses, output fields), and the terminal
    //    quantities of all wires ------------------------------------------------------------------------------
    r = with_traces(std::move(r), x, hs_total, qs_total);
    finalize_solution(r, scene, hs_total, qs_total);
    for (size_t v = 0; v < wires.size(); ++v)
    {
        WireResult3D wr;
        wr.name = wires[v].name;
        wr.current = current[v];
        wr.flux = polygon_flux(A_external, wires[v].points, mu0) + reaction_flux(r, v);
        for (size_t u = 0; u < wires.size(); ++u)
        {
            wr.flux += L[v][u] * current[u];
        }
        wr.voltage = wires[v].resistance * current[v] + cplx(0, w) * wr.flux;
        r.wires.push_back(wr);
    }
    return r;
}

EddyScene with_solved_wire_currents(EddyScene cfg, const EddySolution& r)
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

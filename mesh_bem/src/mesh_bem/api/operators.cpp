#include "operators.hpp"

#include <mesh_bem/assembly/basis.hpp>
#include <mesh_bem/quadrature/rules.hpp>

#include <cmath>

namespace mesh_tools::bem
{

namespace
{
void check_same_mesh(const Space& a, const Space& b, const char* what)
{
    MESH_BEM_CHECK(a.mesh == b.mesh, std::string(what) + ": the spaces live on different meshes");
}

// P1 dof of each mesh node (-1: none)
std::vector<int> p1_of_node(const Space& p1)
{
    MESH_BEM_CHECK(p1.kind == SpaceKind::P1, "expected a P1 space");
    std::vector<int> out(p1.mesh->num_nodes(), -1);
    for (int i = 0; i < p1.ndofs; ++i)
    {
        out[p1.parent_id[i]] = i;
    }
    return out;
}

// Calls `f(cell, point geometry, weight)` for the quadrature points of every cell of `s`
// (segments: Gauss-Legendre `seg` points, triangles: degree `tri`, quads: `sq` x `sq` Gauss);
// `f` sees the slot too.
template <class F> void for_quadrature_points(const Space& s, F&& f, int tri_order = 6, int sq_order = 4, int seg_order = 6)
{
    const Mesh& m = *s.mesh;
    const auto& tri = quad::triangle(tri_order);
    const auto& sq = quad::square(sq_order);
    const auto& seg = quad::gauss_legendre(seg_order);
    for (size_t slot = 0; slot < s.cells.size(); ++slot)
    {
        const int c = s.cells[slot];
        if (m.types[c] == CellType::Tri3)
        {
            const auto g = cell_geo<Tri3>(m, c);
            for (size_t q = 0; q < tri.size(); ++q)
            {
                f(int(slot), tri.x[q], g.eval(tri.x[q]), tri.w[q], CellType::Tri3);
            }
        }
        else if (m.types[c] == CellType::Seg2)
        {
            const auto g = cell_geo<Seg2>(m, c);
            for (size_t q = 0; q < seg.size(); ++q)
            {
                const Vec2 xi = vec2(seg.x[q], 0);
                f(int(slot), xi, g.eval(xi), seg.w[q], CellType::Seg2);
            }
        }
        else
        {
            MESH_BEM_CHECK(m.types[c] == CellType::Quad4, "cells must be segments, triangles or quads");
            const auto g = cell_geo<Quad4>(m, c);
            for (size_t q = 0; q < sq.size(); ++q)
            {
                f(int(slot), sq.x[q], g.eval(sq.x[q]), sq.w[q], CellType::Quad4);
            }
        }
    }
}

// the basis functions of a scalar or vector space at a quadrature point
void basis_at(const LocalBasis& lb, const Vec2& xi, const PointGeo& p, CellType type, BasisAt& b)
{
    if (type == CellType::Tri3)
    {
        eval_basis<Tri3>(lb, xi, p, b);
    }
    else if (type == CellType::Seg2)
    {
        eval_basis<Seg2>(lb, xi, p, b);
    }
    else
    {
        eval_basis<Quad4>(lb, xi, p, b);
    }
}
} // namespace

EvaluatorPtr<cplx> galerkin_operator(OperatorKind op, SpacePtr test, SpacePtr trial, cplx k, const QuadOptions& quad)
{
    OperatorSpec spec;
    spec.op = op;
    spec.k = k;
    spec.kernel = (k == cplx(0) && op != OperatorKind::MaxwellEFIE && op != OperatorKind::MaxwellMFIE)
                      ? KernelKind::Laplace
                      : KernelKind::Helmholtz;
    spec.quad = quad;
    return make_complex_operator(spec, std::move(test), std::move(trial));
}

Matrix<cplx> assemble_dense(OperatorKind op, SpacePtr test, SpacePtr trial, cplx k, const QuadOptions& quad)
{
    return galerkin_operator(op, std::move(test), std::move(trial), k, quad)->dense();
}

std::shared_ptr<HMatrix<cplx>> assemble_hmatrix(OperatorKind op, SpacePtr test, SpacePtr trial, cplx k,
                                                const HMatrixOptions& h, const QuadOptions& quad)
{
    return std::make_shared<HMatrix<cplx>>(galerkin_operator(op, std::move(test), std::move(trial), k, quad), h);
}

OpPtr<cplx> assemble(OperatorKind op, SpacePtr test, SpacePtr trial, cplx k, const Compression& compression,
                     const QuadOptions& quad)
{
    if (compression.kind == Compression::Kind::Dense)
    {
        return dense_operator(
            std::make_shared<const Matrix<cplx>>(assemble_dense(op, std::move(test), std::move(trial), k, quad)));
    }
    return hmatrix_operator<cplx>(assemble_hmatrix(op, std::move(test), std::move(trial), k, compression.hmatrix, quad));
}

OpPtr<cplx> sparse(const Triplets& t)
{
    std::vector<cplx> v(t.v.begin(), t.v.end());
    return sparse_operator(std::make_shared<const SparseMatrix<cplx>>(
        SparseMatrix<cplx>::from_triplets(t.rows, t.cols, t.r, t.c, v)));
}

Triplets mass(const Space& test, const Space& trial, bool twisted)
{
    check_same_mesh(test, trial, "mass");
    return mass_matrix(test, trial, twisted);
}

Triplets gradient_matrix(const Space& p1, const Space& rwg)
{
    check_same_mesh(p1, rwg, "gradient_matrix");
    MESH_BEM_CHECK(rwg.kind == SpaceKind::RWG, "gradient_matrix: second space must be RWG");
    const auto node = p1_of_node(p1);
    Triplets t;
    t.rows = rwg.ndofs;
    t.cols = p1.ndofs;
    for (int i = 0; i < rwg.ndofs; ++i)
    {
        const auto& ed = rwg.topo->edges[rwg.parent_id[i]];
        MESH_BEM_CHECK(node[ed[0]] >= 0 && node[ed[1]] >= 0, "gradient_matrix: edge node without a P1 dof");
        t.r.push_back(i), t.c.push_back(node[ed[1]]), t.v.push_back(1.0);
        t.r.push_back(i), t.c.push_back(node[ed[0]]), t.v.push_back(-1.0);
    }
    return t;
}

Triplets divergence_matrix(const Space& rwg, const Space& p0)
{
    check_same_mesh(rwg, p0, "divergence_matrix");
    MESH_BEM_CHECK(rwg.kind == SpaceKind::RWG && p0.kind == SpaceKind::P0, "divergence_matrix: expects RWG and P0");
    const Mesh& m = *rwg.mesh;
    Triplets t;
    t.rows = p0.ndofs;
    t.cols = rwg.ndofs;
    for (size_t s = 0; s < rwg.cells.size(); ++s)
    {
        const int cell = rwg.cells[s];
        const int slot0 = p0.slot_of_cell[cell];
        MESH_BEM_CHECK(slot0 >= 0, "divergence_matrix: RWG cell outside the P0 space");
        const double area = cell_measure(m, cell);
        for (int j = 0; j < rwg.nlocal(int(s)); ++j)
        {
            if (rwg.dofs[s][j] >= 0)
            {
                t.r.push_back(p0.dofs[slot0][0]), t.c.push_back(rwg.dofs[s][j]);
                t.v.push_back(rwg.signs[s][j] / area);
            }
        }
    }
    return t;
}

// curl_G phi_i = n x grad_G phi_i = (p_{i+2} - p_{i+1}) / (2 |T|) on a flat triangle
std::array<Triplets, 3> surface_curl_matrices(const Space& p1, const Space& p0)
{
    check_same_mesh(p1, p0, "surface_curl_matrices");
    const auto node = p1_of_node(p1);
    const Mesh& m = *p0.mesh;
    std::array<Triplets, 3> C;
    for (auto& t : C)
    {
        t.rows = p0.ndofs;
        t.cols = p1.ndofs;
    }
    for (size_t slot = 0; slot < p0.cells.size(); ++slot)
    {
        const int cell = p0.cells[slot];
        MESH_BEM_CHECK(m.types[cell] == CellType::Tri3, "surface_curl_matrices: triangles only");
        const auto& v = m.cells[cell];
        const Vec3 p[3] = {m.nodes[v[0]], m.nodes[v[1]], m.nodes[v[2]]};
        const double twice_area = norm(cross(p[1] - p[0], p[2] - p[0]));
        for (int i = 0; i < 3; ++i)
        {
            const Vec3 opposite_edge = p[(i + 2) % 3] - p[(i + 1) % 3];
            for (int d = 0; d < 3; ++d)
            {
                C[d].r.push_back(p0.dofs[slot][0]);
                C[d].c.push_back(node[v[i]]);
                C[d].v.push_back(opposite_edge[d] / twice_area);
            }
        }
    }
    return C;
}

std::vector<double> basis_integrals(const Space& s)
{
    MESH_BEM_CHECK(!s.is_vector(), "basis_integrals: scalar spaces only");
    std::vector<double> out(s.ndofs, 0.0);
    for_quadrature_points(s, [&](int slot, const Vec2& xi, const PointGeo& p, double w, CellType type) {
        const LocalBasis lb = local_basis(s, slot);
        BasisAt b;
        basis_at(lb, xi, p, type, b);
        for (int j = 0; j < lb.n; ++j)
        {
            if (lb.dof[j] >= 0)
            {
                out[lb.dof[j]] += w * p.J * b.val[j];
            }
        }
    });
    return out;
}

BatchFieldFn batch(FieldFn f)
{
    return [f = std::move(f)](std::span<const Vec3> x, std::span<CVec3> values) {
        for (size_t i = 0; i < x.size(); ++i)
        {
            values[i] = f(x[i]);
        }
    };
}

std::vector<cplx> edge_circulations(const Space& rwg, const BatchFieldFn& F, int order)
{
    MESH_BEM_CHECK(rwg.kind == SpaceKind::RWG, "edge_circulations: RWG space expected");
    const Mesh& m = *rwg.mesh;
    const auto& g1 = quad::gauss_legendre(order);
    const size_t nq = g1.size();
    std::vector<Vec3> x(size_t(rwg.ndofs) * nq);
    for (int i = 0; i < rwg.ndofs; ++i)
    {
        const auto& ed = rwg.topo->edges[rwg.parent_id[i]];
        const Vec3 a = m.nodes[ed[0]], b = m.nodes[ed[1]];
        for (size_t k = 0; k < nq; ++k)
        {
            x[i * nq + k] = a + g1.x[k] * (b - a);
        }
    }
    std::vector<CVec3> v(x.size());
    F(x, v);
    std::vector<cplx> out(rwg.ndofs, 0.0);
    for (int i = 0; i < rwg.ndofs; ++i)
    {
        const auto& ed = rwg.topo->edges[rwg.parent_id[i]];
        const Vec3 t = m.nodes[ed[1]] - m.nodes[ed[0]];
        for (size_t k = 0; k < nq; ++k)
        {
            const CVec3& H = v[i * nq + k];
            out[i] += g1.w[k] * (H[0] * t[0] + H[1] * t[1] + H[2] * t[2]);
        }
    }
    return out;
}

namespace
{
// all quadrature points of a space, evaluated in one batch; then `use` per point
template <class Use> void with_field_at_quadrature_points(const Space& s, const BatchFieldFn& F, Use&& use)
{
    std::vector<Vec3> x;
    for_quadrature_points(s, [&](int, const Vec2&, const PointGeo& p, double, CellType) { x.push_back(p.x); });
    std::vector<CVec3> v(x.size());
    F(x, v);
    size_t k = 0;
    for_quadrature_points(s, [&](int slot, const Vec2& xi, const PointGeo& p, double w, CellType type) {
        use(slot, xi, p, w, type, v[k++]);
    });
}
} // namespace

std::vector<cplx> normal_components(const Space& p0, const BatchFieldFn& F)
{
    MESH_BEM_CHECK(p0.kind == SpaceKind::P0, "normal_components: P0 space expected");
    std::vector<cplx> flux(p0.ndofs, 0.0);
    std::vector<double> area(p0.ndofs, 0.0);
    with_field_at_quadrature_points(p0, F, [&](int slot, const Vec2&, const PointGeo& p, double w, CellType, const CVec3& H) {
        const int d = p0.dofs[slot][0];
        flux[d] += w * p.J * (H[0] * p.n[0] + H[1] * p.n[1] + H[2] * p.n[2]);
        area[d] += w * p.J;
    });
    for (int i = 0; i < p0.ndofs; ++i)
    {
        flux[i] /= area[i];
    }
    return flux;
}

namespace
{
// the load <g(x), phi_j> of a scalar space, g given at all quadrature points at once
// (degrees as the former transmission right-hand side: segments 6, triangles 8, quads 5 x 5)
template <class Values> std::vector<cplx> scalar_space_load(const Space& s, Values&& values)
{
    MESH_BEM_CHECK(!s.is_vector(), "scalar space (P0 / P1) expected");
    std::vector<Vec3> x;
    std::vector<Vec3> n;
    for_quadrature_points(
        s,
        [&](int, const Vec2&, const PointGeo& p, double, CellType) {
            x.push_back(p.x);
            n.push_back(p.n);
        },
        8, 5, 6);
    const std::vector<cplx> g = values(x, n);
    std::vector<cplx> out(s.ndofs, 0.0);
    size_t k = 0;
    for_quadrature_points(
        s,
        [&](int slot, const Vec2& xi, const PointGeo& p, double w, CellType type) {
            const LocalBasis lb = local_basis(s, slot);
            BasisAt b;
            basis_at(lb, xi, p, type, b);
            const cplx gk = g[k++];
            for (int j = 0; j < lb.n; ++j)
            {
                if (lb.dof[j] >= 0)
                {
                    out[lb.dof[j]] += w * p.J * gk * b.val[j];
                }
            }
        },
        8, 5, 6);
    return out;
}
} // namespace

std::vector<cplx> scalar_load(const Space& s, const ScalarBatchFn& f)
{
    return scalar_space_load(s, [&](const std::vector<Vec3>& x, const std::vector<Vec3>&) {
        std::vector<cplx> v(x.size());
        f(x, v);
        return v;
    });
}

std::vector<cplx> normal_load(const Space& s, const BatchFieldFn& F)
{
    return scalar_space_load(s, [&](const std::vector<Vec3>& x, const std::vector<Vec3>& n) {
        std::vector<CVec3> v(x.size());
        F(x, v);
        std::vector<cplx> out(x.size());
        for (size_t i = 0; i < x.size(); ++i)
        {
            out[i] = v[i][0] * n[i][0] + v[i][1] * n[i][1] + v[i][2] * n[i][2];
        }
        return out;
    });
}

ScalarBatchFn scalar_batch(std::function<cplx(const Vec3&)> f)
{
    return [f = std::move(f)](std::span<const Vec3> x, std::span<cplx> values) {
        for (size_t i = 0; i < x.size(); ++i)
        {
            values[i] = f(x[i]);
        }
    };
}

std::vector<cplx> tangential_load(const Space& rwg, const BatchFieldFn& F)
{
    MESH_BEM_CHECK(rwg.kind == SpaceKind::RWG, "tangential_load: RWG space expected");
    std::vector<cplx> out(rwg.ndofs, 0.0);
    with_field_at_quadrature_points(rwg, F, [&](int slot, const Vec2& xi, const PointGeo& p, double w, CellType type,
                                                const CVec3& H) {
        const LocalBasis lb = local_basis(rwg, slot);
        BasisAt b;
        if (type == CellType::Tri3)
        {
            eval_basis<Tri3>(lb, xi, p, b);
        }
        else
        {
            eval_basis<Quad4>(lb, xi, p, b);
        }
        for (int j = 0; j < lb.n; ++j)
        {
            if (lb.dof[j] >= 0)
            {
                out[lb.dof[j]] += w * p.J * (H[0] * b.vec[j][0] + H[1] * b.vec[j][1] + H[2] * b.vec[j][2]);
            }
        }
    });
    return out;
}

std::vector<std::vector<double>> handle_fields(const Space& rwg, SurfaceCohomology* coh_out,
                                               LoopClassification* loops_out)
{
    MESH_BEM_CHECK(rwg.kind == SpaceKind::RWG, "handle_fields: RWG space expected");
    MESH_BEM_CHECK(rwg.topo->boundary_edges.empty(), "handle_fields: the surface must be closed");
    SurfaceCohomology coh = surface_cohomology(*rwg.mesh, *rwg.topo);
    LoopClassification loops = classify_loops(*rwg.mesh, *rwg.topo, coh);
    std::vector<std::vector<double>> Z(coh.genus, std::vector<double>(rwg.ndofs));
    for (int a = 0; a < coh.genus; ++a)
    {
        for (int i = 0; i < rwg.ndofs; ++i)
        {
            Z[a][i] = loops.current_fields[a].value[rwg.parent_id[i]];
        }
    }
    if (coh_out)
    {
        *coh_out = std::move(coh);
    }
    if (loops_out)
    {
        *loops_out = std::move(loops);
    }
    return Z;
}

FieldFn line_mesh_coil_field(const Mesh& line_mesh, cplx current)
{
    std::vector<std::pair<Vec3, Vec3>> segments;
    segments.reserve(line_mesh.num_cells());
    for (size_t c = 0; c < line_mesh.num_cells(); ++c)
    {
        if (line_mesh.types[c] == CellType::Seg2)
        {
            segments.emplace_back(line_mesh.nodes[line_mesh.cells[c][0]], line_mesh.nodes[line_mesh.cells[c][1]]);
        }
    }
    MESH_BEM_CHECK(!segments.empty(), "line_mesh_coil_field: mesh contains no line (Seg2) cells");
    return line_segments_field(std::move(segments), current);
}

FieldFn line_mesh_coil_potential(const Mesh& line_mesh, cplx current)
{
    std::vector<std::pair<Vec3, Vec3>> segments;
    for (size_t c = 0; c < line_mesh.num_cells(); ++c)
    {
        if (line_mesh.types[c] == CellType::Seg2)
        {
            segments.emplace_back(line_mesh.nodes[line_mesh.cells[c][0]], line_mesh.nodes[line_mesh.cells[c][1]]);
        }
    }
    MESH_BEM_CHECK(!segments.empty(), "line_mesh_coil_potential: mesh contains no line (Seg2) cells");
    return line_segments_potential(std::move(segments), current);
}

Triplets cochain_matrix(const SurfaceCohomology& coh, const Space& rwg)
{
    MESH_BEM_CHECK(rwg.kind == SpaceKind::RWG, "cochain_matrix: needs an RWG space");
    const size_t ne = rwg.topo->edges.size();
    Triplets t;
    t.rows = rwg.ndofs;
    t.cols = int(coh.dual.size());
    for (size_t i = 0; i < coh.dual.size(); ++i)
    {
        MESH_BEM_CHECK(coh.dual[i].value.size() == ne, "cochain_matrix: cohomology of another surface");
        for (int d = 0; d < rwg.ndofs; ++d)
        {
            const double z = coh.dual[i].value[rwg.parent_id[d]];
            if (z != 0)
            {
                t.r.push_back(d), t.c.push_back(int(i)), t.v.push_back(z);
            }
        }
    }
    return t;
}

} // namespace mesh_tools::bem

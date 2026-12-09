// Fast evaluation of layer potentials at many points: see fast_potential.hpp for the idea.
//
// Notation (as in the header):
//   x_i  target points (i < M),  y_j  quadrature points of the surface (j < N)
//   d = x - y, r = |d|,  G = G(r),  F = G'(r) / r   (so grad_x G = F d)
//   kernel 0: G        kernels 1, 2, 3: F d_1, F d_2, F d_3
//   D0 (N x n0): densities applied with kernel 0 (single layers: 1 column, vector single
//                layers: 3 columns)
//   D1 (N x n1): densities applied with kernels 1..3 (curls and double layers: 3 columns,
//                gradients: 1)
//   Y0 = K_0 D0 (M x n0),  Y1..Y3 = K_1..K_3 D1 (M x n1), combined into the potentials at
//   the end. All matrices are stored row-major (one row per point).
#include "fast_potential.hpp"

#include <mesh_bem/assembly/adaptive_quadrature.hpp>
#include <mesh_bem/assembly/basis.hpp>
#include <mesh_bem/core/profile.hpp>
#include <mesh_bem/hmatrix/hmatrix.hpp>
#include <mesh_bem/kernel/kernels.hpp>

#include <mesh_bem/core/omp.hpp>

#include <algorithm>
#include <cmath>

namespace mesh_tools::bem
{

namespace
{

// where the densities of a term live: matrix 0 (kernel G) or 1 (kernels F d_c), first column
struct TermColumns
{
    int matrix = 0;
    int offset = 0;
};

// the densities of all terms at one quadrature point (xi, q) of `cell` with weight w
template <class C>
void point_densities(const std::vector<PotentialTerm>& terms, const std::vector<TermColumns>& columns, int cell,
                     const Vec2& xi, const PointGeo& q, double w, cplx* d0, cplx* d1)
{
    BasisAt b;
    for (size_t t = 0; t < terms.size(); ++t)
    {
        const Space& space = *terms[t].space;
        const std::vector<cplx>& coeffs = *terms[t].coeffs;
        cplx* out = (columns[t].matrix == 0 ? d0 : d1) + columns[t].offset;
        const FieldPotential kind = terms[t].kind;
        const bool vector_density = kind != FieldPotential::SingleLayer && kind != FieldPotential::GradientSingleLayer;
        std::fill(out, out + (vector_density ? 3 : 1), cplx(0));
        const int slot = space.slot_of_cell[cell];
        if (slot < 0)
        {
            continue; // this term has no support on the cell
        }
        const LocalBasis lb = local_basis(space, slot);
        eval_basis<C>(lb, xi, q, b);
        cplx value = 0; // scalar function value (all kinds except the vector single layers)
        for (int l = 0; l < lb.n; ++l)
        {
            if (lb.dof[l] < 0)
            {
                continue;
            }
            const cplx c = w * coeffs[lb.dof[l]];
            if (space.is_vector())
            {
                for (int a = 0; a < 3; ++a)
                {
                    out[a] += c * b.vec[l][a];
                }
            }
            else
            {
                value += c * b.val[l];
            }
        }
        if (kind == FieldPotential::DoubleLayer || kind == FieldPotential::NormalSingleLayer)
        {
            for (int a = 0; a < 3; ++a)
            {
                // u n_y: the double layer is -sum_c (F d_c) (u n_c), the normal single layer G u n
                out[a] = value * q.n[a];
            }
        }
        else if (!space.is_vector())
        {
            out[0] = value;
        }
    }
}

// calls fn(xi, q, w) for the quadrature points of a cell, dispatching on the cell type
template <class Fn> void for_cell_points(const Mesh& m, int cell, const Vec3& x, int max_depth, Fn&& fn)
{
    switch (m.types[cell])
    {
    case CellType::Seg2:
        detail::integrate_cell_adaptive(
            cell_geo<Seg2>(m, cell), x, max_depth,
            [&](const Vec2& xi, const PointGeo& q, double w) { fn.template operator()<Seg2>(xi, q, w); });
        break;
    case CellType::Tri3:
        detail::integrate_cell_adaptive(
            cell_geo<Tri3>(m, cell), x, max_depth,
            [&](const Vec2& xi, const PointGeo& q, double w) { fn.template operator()<Tri3>(xi, q, w); });
        break;
    case CellType::Quad4:
        detail::integrate_cell_adaptive(
            cell_geo<Quad4>(m, cell), x, max_depth,
            [&](const Vec2& xi, const PointGeo& q, double w) { fn.template operator()<Quad4>(xi, q, w); });
        break;
    }
}

// result rows of the four kernels for one point
struct RowRefs
{
    cplx* y0;
    cplx* y[3];
};

template <class Kern> struct Evaluation
{
    const Kern& kernel;
    int n0, n1;

    // the four kernel values; false if x == y
    bool kernels(const Vec3& x, const Vec3& y, cplx& G, cplx* Fd) const
    {
        const Vec3 d = x - y;
        const double r = norm(d);
        if (r == 0)
        {
            return false;
        }
        typename Kern::T g, f;
        kernel.eval(r, g, f);
        G = g;
        for (int c = 0; c < 3; ++c)
        {
            Fd[c] = cplx(f) * d[c];
        }
        return true;
    }

    // rows += scale * kernels(x, y) * densities
    void accumulate(const Vec3& x, const Vec3& y, const cplx* d0, const cplx* d1, double scale,
                    const RowRefs& rows) const
    {
        cplx G, Fd[3];
        if (!kernels(x, y, G, Fd))
        {
            return;
        }
        G *= scale;
        for (int c = 0; c < n0; ++c)
        {
            rows.y0[c] += G * d0[c];
        }
        for (int a = 0; a < 3; ++a)
        {
            const cplx f = scale * Fd[a];
            for (int c = 0; c < n1; ++c)
            {
                rows.y[a][c] += f * d1[c];
            }
        }
    }

    // single entry of kernel kappa (0: G, 1..3: F d_c)
    cplx entry(int kappa, const Vec3& x, const Vec3& y) const
    {
        cplx G, Fd[3];
        if (!kernels(x, y, G, Fd))
        {
            return 0.0;
        }
        return kappa == 0 ? G : Fd[kappa - 1];
    }
};

double box_gap(const ClusterTree::Node& a, const ClusterTree::Node& b)
{
    double s = 0;
    for (int d = 0; d < 3; ++d)
    {
        const double g = std::max({0.0, a.lo[d] - b.hi[d], b.lo[d] - a.hi[d]});
        s += g * g;
    }
    return std::sqrt(s);
}

template <class Kern>
std::vector<std::vector<CVec3>> evaluate_fast(const Kern& kernel, double decay, const std::vector<PotentialTerm>& terms,
                                              const std::vector<Vec3>& points, const FastPotentialOptions& opt)
{
    const Mesh& m = *terms[0].space->mesh;
    const size_t M = points.size();

    // ------------------------------------------------ columns of the density matrices
    std::vector<TermColumns> columns(terms.size());
    int n0 = 0, n1 = 0;
    for (size_t t = 0; t < terms.size(); ++t)
    {
        MESH_BEM_CHECK(terms[t].space->mesh == terms[0].space->mesh,
                    "evaluate_vector_potentials: terms on different meshes");
        MESH_BEM_CHECK(int(terms[t].coeffs->size()) == terms[t].space->ndofs, "evaluate_vector_potentials: size mismatch");
        const FieldPotential kind = terms[t].kind;
        const bool needs_rwg =
            kind == FieldPotential::VectorSingleLayer || kind == FieldPotential::CurlVectorSingleLayer;
        MESH_BEM_CHECK(needs_rwg == terms[t].space->is_vector(),
                    "evaluate_vector_potentials: (curl) vector single layers need RWG, the others a scalar space");
        switch (kind)
        {
        case FieldPotential::SingleLayer:
            columns[t] = {0, n0};
            n0 += 1;
            break;
        case FieldPotential::VectorSingleLayer:
        case FieldPotential::NormalSingleLayer:
            columns[t] = {0, n0};
            n0 += 3;
            break;
        case FieldPotential::GradientSingleLayer:
            columns[t] = {1, n1};
            n1 += 1;
            break;
        case FieldPotential::DoubleLayer:
        case FieldPotential::CurlVectorSingleLayer:
            columns[t] = {1, n1};
            n1 += 3;
            break;
        }
    }
    const Evaluation<Kern> ev{kernel, n0, n1};

    // ------------------------------------------------ sources: fixed rule on every cell
    std::vector<char> used(m.num_cells(), 0);
    for (const auto& term : terms)
    {
        for (int c : term.space->cells)
        {
            used[c] = 1;
        }
    }
    std::vector<int> cells;
    for (size_t c = 0; c < m.num_cells(); ++c)
    {
        if (used[c])
        {
            cells.push_back(int(c));
        }
    }
    // Two cached rules per cell, with the densities of all terms at their points:
    //   fixed  (n = 3)  what the adaptive quadrature uses beyond 4 cell diameters
    //   medium (n = 5)  what it uses for triangles / segments between 1.5 and 4 diameters
    struct CachedRule
    {
        std::vector<int> first; // per cell: first point (size cells + 1)
        std::vector<Vec3> y;
        std::vector<cplx> D0, D1;
    };
    CachedRule fixed, medium;
    std::vector<Vec3> centers(cells.size());
    std::vector<double> diameters(cells.size()), near_radius(cells.size());
    {
        std::vector<cplx> d0(n0), d1(n1);
        auto add_rule = [&](CachedRule& rule, int c, const Vec3& seen_from) {
            rule.first.push_back(int(rule.y.size()));
            for_cell_points(m, c, seen_from, 0, [&]<class C>(const Vec2& xi, const PointGeo& q, double w) {
                point_densities<C>(terms, columns, c, xi, q, w, d0.data(), d1.data());
                rule.y.push_back(q.x);
                rule.D0.insert(rule.D0.end(), d0.begin(), d0.end());
                rule.D1.insert(rule.D1.end(), d1.begin(), d1.end());
            });
        };
        for (size_t u = 0; u < cells.size(); ++u)
        {
            const int c = cells[u];
            const double h = cell_diameter(m, c);
            centers[u] = cell_center(m, c);
            diameters[u] = h;
            // corrections are needed within 4 diameters of the centre of each initial piece
            // of the adaptive quadrature; one more diameter covers the two pieces of quads
            near_radius[u] = 5 * h;
            add_rule(fixed, c, centers[u] + vec3(10 * h, 0, 0));
            add_rule(medium, c, centers[u] + vec3(2 * h, 0, 0));
        }
        fixed.first.push_back(int(fixed.y.size()));
        medium.first.push_back(int(medium.y.size()));
    }
    const std::vector<Vec3>& y = fixed.y;
    const std::vector<cplx>& D0 = fixed.D0;
    const std::vector<cplx>& D1 = fixed.D1;
    const size_t N = y.size();

    // ------------------------------------------------ far + near field with fixed rule
    std::vector<cplx> Y0(M * n0), Y[3];
    for (auto& v : Y)
    {
        v.assign(M * n1, 0.0);
    }
    {
        profile::Scope scope("fixed rule (ACA far field)");
        const ClusterTree targets = build_cluster_tree(points, std::vector<double>(M, 0.0), opt.leaf_size);
        const ClusterTree sources = build_cluster_tree(y, std::vector<double>(N, 0.0), opt.leaf_size);
        struct Block
        {
            int t, s;
            bool admissible;
        };
        std::vector<Block> blocks;
        const double negligible_distance = decay > 0 ? std::log(100.0 / opt.eps) / decay : 1e300;
        std::vector<std::pair<int, int>> stack{{0, 0}};
        while (!stack.empty())
        {
            const auto [t, s] = stack.back();
            stack.pop_back();
            const auto& tn = targets.nodes[t];
            const auto& sn = sources.nodes[s];
            if (tn.end == tn.begin || sn.end == sn.begin)
            {
                continue;
            }
            const double gap = box_gap(tn, sn);
            if (gap > negligible_distance)
            {
                continue; // exp(-Im k r) has decayed: the block is zero
            }
            if (opt.fast && std::min(tn.diameter(), sn.diameter()) <= opt.eta * gap)
            {
                blocks.push_back({t, s, true});
            }
            else if (tn.leaf() && sn.leaf())
            {
                blocks.push_back({t, s, false});
            }
            else if (sn.leaf() || (!tn.leaf() && tn.diameter() >= sn.diameter()))
            {
                stack.push_back({tn.child[0], s});
                stack.push_back({tn.child[1], s});
            }
            else
            {
                stack.push_back({t, sn.child[0]});
                stack.push_back({t, sn.child[1]});
            }
        }

        const int num_threads = omp_get_max_threads();
        struct Buffers
        {
            std::vector<cplx> y0, y[3];
        };
        std::vector<Buffers> buffers(num_threads);
        const int num_kernels = m.dim == 2 ? 3 : 4; // 2D: d_3 = 0, kernel 3 vanishes
#pragma omp parallel
        {
            Buffers& buf = buffers[omp_get_thread_num()];
            buf.y0.assign(M * n0, 0.0);
            for (auto& v : buf.y)
            {
                v.assign(M * n1, 0.0);
            }
            auto rows_of = [&](size_t i) {
                return RowRefs{buf.y0.data() + i * n0,
                               {buf.y[0].data() + i * n1, buf.y[1].data() + i * n1, buf.y[2].data() + i * n1}};
            };
            auto direct = [&](const Block& b) {
                const auto& tn = targets.nodes[b.t];
                const auto& sn = sources.nodes[b.s];
                for (int p = tn.begin; p < tn.end; ++p)
                {
                    const size_t i = targets.perm[p];
                    const RowRefs rows = rows_of(i);
                    for (int q = sn.begin; q < sn.end; ++q)
                    {
                        const size_t j = sources.perm[q];
                        ev.accumulate(points[i], y[j], D0.data() + j * n0, D1.data() + j * n1, 1.0, rows);
                    }
                }
            };
#pragma omp for schedule(dynamic, 4)
            for (size_t k = 0; k < blocks.size(); ++k)
            {
                const Block& b = blocks[k];
                const auto& tn = targets.nodes[b.t];
                const auto& sn = sources.nodes[b.s];
                const int rows = tn.end - tn.begin, cols = sn.end - sn.begin;
                if (!b.admissible || std::min(rows, cols) < opt.aca_min_size)
                {
                    direct(b);
                    continue;
                }
                // ACA of every kernel that is applied to some density
                Matrix<cplx> U[4], V[4];
                bool ok = true;
                for (int kappa = 0; kappa < num_kernels && ok; ++kappa)
                {
                    if ((kappa == 0 ? n0 : n1) == 0)
                    {
                        continue;
                    }
                    auto get_row = [&](int ii, cplx* row) {
                        const Vec3& x = points[targets.perm[tn.begin + ii]];
                        for (int jj = 0; jj < cols; ++jj)
                        {
                            row[jj] = ev.entry(kappa, x, y[sources.perm[sn.begin + jj]]);
                        }
                    };
                    auto get_col = [&](int jj, cplx* col) {
                        const Vec3& yj = y[sources.perm[sn.begin + jj]];
                        for (int ii = 0; ii < rows; ++ii)
                        {
                            col[ii] = ev.entry(kappa, points[targets.perm[tn.begin + ii]], yj);
                        }
                    };
                    ok = aca<cplx>(rows, cols, get_row, get_col, opt.eps, std::min(rows, cols) / 2, U[kappa], V[kappa]);
                }
                if (!ok)
                {
                    direct(b);
                    continue;
                }
                // Y_kappa(block rows) += U (V^T D(block cols))
                std::vector<cplx> tmp;
                for (int kappa = 0; kappa < num_kernels; ++kappa)
                {
                    const int nc = kappa == 0 ? n0 : n1;
                    if (nc == 0)
                    {
                        continue;
                    }
                    const std::vector<cplx>& D = kappa == 0 ? D0 : D1;
                    std::vector<cplx>& out = kappa == 0 ? buf.y0 : buf.y[kappa - 1];
                    const int rank = U[kappa].cols;
                    tmp.assign(size_t(rank) * nc, 0.0);
                    for (int l = 0; l < rank; ++l)
                    {
                        const cplx* v = V[kappa].col(l);
                        cplx* t = tmp.data() + size_t(l) * nc;
                        for (int jj = 0; jj < cols; ++jj)
                        {
                            const cplx* d = D.data() + size_t(sources.perm[sn.begin + jj]) * nc;
                            for (int c = 0; c < nc; ++c)
                            {
                                t[c] += v[jj] * d[c];
                            }
                        }
                    }
                    for (int ii = 0; ii < rows; ++ii)
                    {
                        cplx* o = out.data() + size_t(targets.perm[tn.begin + ii]) * nc;
                        for (int l = 0; l < rank; ++l)
                        {
                            const cplx u = U[kappa](ii, l);
                            const cplx* t = tmp.data() + size_t(l) * nc;
                            for (int c = 0; c < nc; ++c)
                            {
                                o[c] += u * t[c];
                            }
                        }
                    }
                }
            }
        }
        for (const Buffers& buf : buffers)
        {
            for (size_t i = 0; i < Y0.size(); ++i)
            {
                Y0[i] += buf.y0[i];
            }
            for (int a = 0; a < 3; ++a)
            {
                for (size_t i = 0; i < Y[a].size(); ++i)
                {
                    Y[a][i] += buf.y[a][i];
                }
            }
        }
    }

    // ------------------------------------------------ near field: fixed rule -> adaptive
    {
        profile::Scope scope("near-surface correction");
        const ClusterTree near_tree = build_cluster_tree(centers, near_radius, 16);
#pragma omp parallel
        {
            std::vector<cplx> d0(n0), d1(n1);
            std::vector<int> stack;
#pragma omp for schedule(dynamic, 64)
            for (size_t i = 0; i < M; ++i)
            {
                const Vec3& x = points[i];
                const RowRefs rows{Y0.data() + i * n0,
                                   {Y[0].data() + i * n1, Y[1].data() + i * n1, Y[2].data() + i * n1}};
                stack.assign(1, 0);
                while (!stack.empty())
                {
                    const auto& node = near_tree.nodes[stack.back()];
                    stack.pop_back();
                    bool inside = node.end > node.begin;
                    for (int d = 0; d < 3 && inside; ++d)
                    {
                        inside = x[d] >= node.lo[d] && x[d] <= node.hi[d];
                    }
                    if (!inside)
                    {
                        continue;
                    }
                    if (!node.leaf())
                    {
                        stack.push_back(node.child[0]);
                        stack.push_back(node.child[1]);
                        continue;
                    }
                    for (int p = node.begin; p < node.end; ++p)
                    {
                        const int u = near_tree.perm[p];
                        if (norm(x - centers[u]) > near_radius[u])
                        {
                            continue;
                        }
                        const int c = cells[u];
                        const double dist = norm(x - centers[u]), h = diameters[u];
                        const bool single_piece = m.types[c] != CellType::Quad4; // tri / segment
                        if (single_piece && dist > 4 * h)
                        {
                            continue; // the fixed rule is what the adaptive quadrature uses
                        }
                        // remove the fixed rule ...
                        auto apply_rule = [&](const CachedRule& rule, double sign) {
                            for (int j = rule.first[u]; j < rule.first[u + 1]; ++j)
                            {
                                ev.accumulate(x, rule.y[j], rule.D0.data() + size_t(j) * n0,
                                              rule.D1.data() + size_t(j) * n1, sign, rows);
                            }
                        };
                        apply_rule(fixed, -1.0);
                        // ... and add what the adaptive quadrature does: the cached medium rule
                        // between 1.5 and 4 diameters, subdivision closer than that
                        if (single_piece && dist >= 1.5 * h)
                        {
                            apply_rule(medium, 1.0);
                            continue;
                        }
                        for_cell_points(m, c, x, opt.max_depth,
                                        [&]<class C>(const Vec2& xi, const PointGeo& q, double w) {
                                            point_densities<C>(terms, columns, c, xi, q, w, d0.data(), d1.data());
                                            ev.accumulate(x, q.x, d0.data(), d1.data(), 1.0, rows);
                                        });
                    }
                }
            }
        }
    }

    // ------------------------------------------------ potentials from the kernel products
    std::vector<std::vector<CVec3>> out(terms.size(), std::vector<CVec3>(M, CVec3{}));
    for (size_t t = 0; t < terms.size(); ++t)
    {
        const int o = columns[t].offset;
        for (size_t i = 0; i < M; ++i)
        {
            CVec3& v = out[t][i];
            const cplx* y1 = Y[0].data() + i * n1 + o; // F d_1 applied to the term's columns
            const cplx* y2 = Y[1].data() + i * n1 + o;
            const cplx* y3 = Y[2].data() + i * n1 + o;
            switch (terms[t].kind)
            {
            case FieldPotential::SingleLayer:
                v[0] = Y0[i * n0 + o];
                break;
            case FieldPotential::DoubleLayer:
                v[0] = -(y1[0] + y2[1] + y3[2]);
                break;
            case FieldPotential::VectorSingleLayer:
            case FieldPotential::NormalSingleLayer:
                for (int a = 0; a < 3; ++a)
                {
                    v[a] = Y0[i * n0 + o + a];
                }
                break;
            case FieldPotential::CurlVectorSingleLayer:
                // (F d) x phi:  component a = F (d_b phi_c - d_c phi_b)
                v[0] = y2[2] - y3[1];
                v[1] = y3[0] - y1[2];
                v[2] = y1[1] - y2[0];
                break;
            case FieldPotential::GradientSingleLayer:
                v[0] = y1[0];
                v[1] = y2[0];
                v[2] = y3[0];
                break;
            }
        }
    }
    return out;
}

} // namespace

std::vector<std::vector<CVec3>> evaluate_vector_potentials(KernelKind kernel, cplx k,
                                                           const std::vector<PotentialTerm>& terms,
                                                           const std::vector<Vec3>& points,
                                                           const FastPotentialOptions& opt)
{
    if (terms.empty() || points.empty())
    {
        return std::vector<std::vector<CVec3>>(terms.size(), std::vector<CVec3>(points.size(), CVec3{}));
    }
    profile::Scope scope("layer potentials at points");
    const bool d2 = terms[0].space->mesh->dim == 2;
    if (kernel == KernelKind::Laplace)
    {
        return d2 ? evaluate_fast(Laplace2{}, 0.0, terms, points, opt)
                  : evaluate_fast(Laplace3{}, 0.0, terms, points, opt);
    }
    const double decay = std::max(0.0, k.imag());
    return d2 ? evaluate_fast(Helmholtz2(k), decay, terms, points, opt)
              : evaluate_fast(Helmholtz3(k), decay, terms, points, opt);
}

} // namespace mesh_tools::bem

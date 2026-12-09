#include "potential.hpp"

#include <mesh_bem/assembly/adaptive_quadrature.hpp>
#include <mesh_bem/assembly/basis.hpp>
#include <mesh_bem/kernel/kernels.hpp>
#include <mesh_bem/quadrature/rules.hpp>

namespace mesh_tools::bem
{

namespace
{

// A region of the reference cell: a triangle (3 corners) or an interval (2 corners)
struct RefPiece
{
    Vec2 a, b, c;
    int depth;
};

template <class Kern, class C>
void integrate_cell(const Kern& kern, PotentialKind kind, const CellGeo<C>& g, const LocalBasis& lb,
                    const cplx* coeff_local, const Vec3& x, int max_depth, cplx& acc)
{
    const double h = g.diameter();
    // initial pieces: the cell itself (quads: two triangles)
    RefPiece stack[256];
    int top = 0;
    if constexpr (C::type == CellType::Seg2)
    {
        stack[top++] = {vec2(0, 0), vec2(1, 0), vec2(0, 0), 0};
    }
    else if constexpr (C::type == CellType::Tri3)
    {
        stack[top++] = {vec2(0, 0), vec2(1, 0), vec2(0, 1), 0};
    }
    else
    {
        stack[top++] = {vec2(0, 0), vec2(1, 0), vec2(1, 1), 0};
        stack[top++] = {vec2(0, 0), vec2(1, 1), vec2(0, 1), 0};
    }
    BasisAt b;
    while (top > 0)
    {
        const RefPiece p = stack[--top];
        // physical size and distance of this piece
        const double scale = std::pow(0.5, p.depth);
        Vec2 mid;
        if constexpr (C::type == CellType::Seg2)
        {
            mid = 0.5 * (p.a + p.b);
        }
        else
        {
            mid = (1.0 / 3) * (p.a + p.b + p.c);
        }
        const double dist = norm(g.eval(mid).x - x);
        const double size = h * scale;
        if (dist < 1.5 * size && p.depth < max_depth && top + 4 < 256)
        {
            // split: interval in 2, triangle in 4
            if constexpr (C::type == CellType::Seg2)
            {
                stack[top++] = {p.a, mid, mid, p.depth + 1};
                stack[top++] = {mid, p.b, mid, p.depth + 1};
            }
            else
            {
                const Vec2 ab = 0.5 * (p.a + p.b), bc = 0.5 * (p.b + p.c), ca = 0.5 * (p.c + p.a);
                stack[top++] = {p.a, ab, ca, p.depth + 1};
                stack[top++] = {ab, p.b, bc, p.depth + 1};
                stack[top++] = {ca, bc, p.c, p.depth + 1};
                stack[top++] = {ab, bc, ca, p.depth + 1};
            }
            continue;
        }
        const int n = dist > 4 * size ? 3 : (dist > 1.5 * size ? 5 : 8);
        auto point = [&](const Vec2& xi, double w) {
            const PointGeo q = g.eval(xi);
            eval_basis<C>(lb, xi, q, b);
            cplx f = 0;
            for (int j = 0; j < lb.n; ++j)
            {
                if (lb.dof[j] >= 0)
                {
                    f += coeff_local[j] * b.val[j];
                }
            }
            const Vec3 d = x - q.x;
            const double r = norm(d);
            if (r == 0)
            {
                return;
            }
            typename Kern::T G, F;
            kern.eval(r, G, F);
            const cplx kval = kind == PotentialKind::SingleLayer ? cplx(G) : cplx(-F * dot(d, q.n));
            acc += w * q.J * kval * f;
        };
        if constexpr (C::type == CellType::Seg2)
        {
            const auto& r = quad::gauss_legendre(n);
            const double len = p.b[0] - p.a[0];
            for (size_t i = 0; i < r.size(); ++i)
            {
                point(vec2(p.a[0] + len * r.x[i], 0), r.w[i] * len);
            }
        }
        else
        {
            const auto& r = quad::triangle(2 * n - 1);
            const Vec2 e1 = p.b - p.a, e2 = p.c - p.a;
            const double det = std::abs(e1[0] * e2[1] - e1[1] * e2[0]);
            for (size_t i = 0; i < r.size(); ++i)
            {
                point(p.a + r.x[i][0] * e1 + r.x[i][1] * e2, r.w[i] * det);
            }
        }
    }
}

template <class Kern>
std::vector<cplx> evaluate(const Kern& kern, const PotentialSpec& spec, const Space& s, const std::vector<cplx>& coeffs,
                           const std::vector<Vec3>& points)
{
    MESH_BEM_CHECK(!s.is_vector(), "potentials of vector spaces are not implemented");
    MESH_BEM_CHECK(int(coeffs.size()) == s.ndofs, "potential: coefficient size mismatch");
    const Mesh& m = *s.mesh;
    std::vector<cplx> out(points.size());
#pragma omp parallel for schedule(dynamic, 16)
    for (size_t i = 0; i < points.size(); ++i)
    {
        cplx acc = 0;
        for (size_t k = 0; k < s.cells.size(); ++k)
        {
            const int c = s.cells[k];
            const LocalBasis lb = local_basis(s, int(k));
            cplx cl[4];
            for (int j = 0; j < lb.n; ++j)
            {
                cl[j] = lb.dof[j] >= 0 ? coeffs[lb.dof[j]] : 0.0;
            }
            switch (m.types[c])
            {
            case CellType::Seg2:
                integrate_cell(kern, spec.kind, cell_geo<Seg2>(m, c), lb, cl, points[i], spec.max_depth, acc);
                break;
            case CellType::Tri3:
                integrate_cell(kern, spec.kind, cell_geo<Tri3>(m, c), lb, cl, points[i], spec.max_depth, acc);
                break;
            case CellType::Quad4:
                integrate_cell(kern, spec.kind, cell_geo<Quad4>(m, c), lb, cl, points[i], spec.max_depth, acc);
                break;
            }
        }
        out[i] = acc;
    }
    return out;
}

template <class C>
void rwg_cell_functionals(const CellGeo<C>& g, const LocalBasis& lb, const Vec3& x, const Vec3& dl, int max_depth,
                          double* sl, double* cu)
{
    const double h = g.diameter();
    RefPiece stack[512];
    int top = 0;
    if constexpr (C::type == CellType::Tri3)
    {
        stack[top++] = {vec2(0, 0), vec2(1, 0), vec2(0, 1), 0};
    }
    else
    {
        stack[top++] = {vec2(0, 0), vec2(1, 0), vec2(1, 1), 0};
        stack[top++] = {vec2(0, 0), vec2(1, 1), vec2(0, 1), 0};
    }
    BasisAt b;
    while (top > 0)
    {
        const RefPiece p = stack[--top];
        const Vec2 mid = (1.0 / 3) * (p.a + p.b + p.c);
        const double dist = norm(g.eval(mid).x - x);
        const double size = h * std::pow(0.5, p.depth);
        if (dist < 2.0 * size && p.depth < max_depth && top + 4 < 512)
        {
            const Vec2 ab = 0.5 * (p.a + p.b), bc = 0.5 * (p.b + p.c), ca = 0.5 * (p.c + p.a);
            stack[top++] = {p.a, ab, ca, p.depth + 1};
            stack[top++] = {ab, p.b, bc, p.depth + 1};
            stack[top++] = {ca, bc, p.c, p.depth + 1};
            stack[top++] = {ab, bc, ca, p.depth + 1};
            continue;
        }
        const int n = dist > 4 * size ? 3 : 5;
        const auto& r = quad::triangle(2 * n - 1);
        const Vec2 e1 = p.b - p.a, e2 = p.c - p.a;
        const double det = std::abs(e1[0] * e2[1] - e1[1] * e2[0]);
        for (size_t i = 0; i < r.size(); ++i)
        {
            const Vec2 xi = p.a + r.x[i][0] * e1 + r.x[i][1] * e2;
            const PointGeo q = g.eval(xi);
            eval_basis<C>(lb, xi, q, b);
            const Vec3 d = x - q.x;
            const double rr = norm(d);
            if (rr == 0)
            {
                continue;
            }
            double G, F;
            Laplace3{}.eval(rr, G, F);
            const double w = r.w[i] * det * q.J;
            for (int j = 0; j < lb.n; ++j)
            {
                sl[j] += w * G * dot(dl, b.vec[j]);
                cu[j] += w * F * dot(dl, cross(d, b.vec[j]));
            }
        }
    }
}

} // namespace

namespace
{
template <class Kern>
std::vector<CVec3> vector_potential(const Kern& kernel, VectorPotentialKind kind, const Space& s,
                                    const std::vector<cplx>& coeffs, const std::vector<Vec3>& points, int max_depth)
{
    MESH_BEM_CHECK(int(coeffs.size()) == s.ndofs, "vector potential: coefficient size mismatch");
    MESH_BEM_CHECK((kind == VectorPotentialKind::GradientSingleLayer) != s.is_vector(),
                "vector potential: (curl) vector single layers need RWG, the gradient a scalar space");
    const Mesh& m = *s.mesh;
    std::vector<CVec3> out(points.size());
#pragma omp parallel for schedule(dynamic, 8)
    for (size_t i = 0; i < points.size(); ++i)
    {
        const Vec3 x = points[i];
        CVec3 acc{};
        for (size_t k = 0; k < s.cells.size(); ++k)
        {
            const int c = s.cells[k];
            const LocalBasis lb = local_basis(s, int(k));
            cplx local_coeff[4];
            for (int j = 0; j < lb.n; ++j)
            {
                local_coeff[j] = lb.dof[j] >= 0 ? coeffs[lb.dof[j]] : 0.0;
            }
            auto add = [&]<class C>(const CellGeo<C>& g) {
                BasisAt b;
                detail::integrate_cell_adaptive(g, x, max_depth, [&](const Vec2& xi, const PointGeo& q, double w) {
                    const Vec3 d = x - q.x;
                    const double r = norm(d);
                    if (r == 0)
                    {
                        return;
                    }
                    typename Kern::T G, dG_over_r;
                    kernel.eval(r, G, dG_over_r);
                    eval_basis<C>(lb, xi, q, b);
                    if (kind == VectorPotentialKind::GradientSingleLayer)
                    {
                        cplx f = 0;
                        for (int j = 0; j < lb.n; ++j)
                        {
                            f += local_coeff[j] * b.val[j];
                        }
                        const cplx factor = w * cplx(dG_over_r) * f; // grad_x G = dG_over_r d
                        for (int dd = 0; dd < 3; ++dd)
                        {
                            acc[dd] += factor * d[dd];
                        }
                        return;
                    }
                    // the RWG field at y
                    CVec3 phi{};
                    for (int j = 0; j < lb.n; ++j)
                    {
                        for (int dd = 0; dd < 3; ++dd)
                        {
                            phi[dd] += local_coeff[j] * b.vec[j][dd];
                        }
                    }
                    if (kind == VectorPotentialKind::VectorSingleLayer)
                    {
                        for (int dd = 0; dd < 3; ++dd)
                        {
                            acc[dd] += w * cplx(G) * phi[dd];
                        }
                    }
                    else // grad_x G x phi = dG_over_r (d x phi)
                    {
                        const CVec3 dc{{d[0], d[1], d[2]}};
                        const CVec3 cr = cross(dc, phi);
                        for (int dd = 0; dd < 3; ++dd)
                        {
                            acc[dd] += w * cplx(dG_over_r) * cr[dd];
                        }
                    }
                });
            };
            switch (m.types[c])
            {
            case CellType::Seg2:
                add(cell_geo<Seg2>(m, c));
                break;
            case CellType::Tri3:
                add(cell_geo<Tri3>(m, c));
                break;
            case CellType::Quad4:
                add(cell_geo<Quad4>(m, c));
                break;
            }
        }
        out[i] = acc;
    }
    return out;
}
} // namespace

std::vector<CVec3> evaluate_vector_potential(VectorPotentialKind kind, KernelKind kernel, cplx k, const Space& space,
                                             const std::vector<cplx>& coeffs, const std::vector<Vec3>& points,
                                             int max_depth)
{
    const bool d2 = space.mesh->dim == 2;
    if (kernel == KernelKind::Laplace)
    {
        return d2 ? vector_potential(Laplace2{}, kind, space, coeffs, points, max_depth)
                  : vector_potential(Laplace3{}, kind, space, coeffs, points, max_depth);
    }
    return d2 ? vector_potential(Helmholtz2(k), kind, space, coeffs, points, max_depth)
              : vector_potential(Helmholtz3(k), kind, space, coeffs, points, max_depth);
}

RwgLineFunctionals rwg_line_functionals(const Space& s, const std::vector<Vec3>& points, const std::vector<Vec3>& dl,
                                        int max_depth)
{
    MESH_BEM_CHECK(s.kind == SpaceKind::RWG, "rwg_line_functionals needs an RWG space");
    const Mesh& m = *s.mesh;
    RwgLineFunctionals out;
    out.sl.assign(s.ndofs, 0.0);
    out.curl.assign(s.ndofs, 0.0);
#pragma omp parallel
    {
        std::vector<double> sl(s.ndofs, 0.0), cu(s.ndofs, 0.0);
#pragma omp for schedule(dynamic, 4)
        for (size_t k = 0; k < s.cells.size(); ++k)
        {
            const int c = s.cells[k];
            const LocalBasis lb = local_basis(s, int(k));
            double a[4], b[4];
            for (size_t i = 0; i < points.size(); ++i)
            {
                std::fill(a, a + 4, 0.0);
                std::fill(b, b + 4, 0.0);
                if (m.types[c] == CellType::Tri3)
                {
                    rwg_cell_functionals(cell_geo<Tri3>(m, c), lb, points[i], dl[i], max_depth, a, b);
                }
                else
                {
                    rwg_cell_functionals(cell_geo<Quad4>(m, c), lb, points[i], dl[i], max_depth, a, b);
                }
                for (int j = 0; j < lb.n; ++j)
                {
                    if (lb.dof[j] >= 0)
                    {
                        sl[lb.dof[j]] += a[j], cu[lb.dof[j]] += b[j];
                    }
                }
            }
        }
#pragma omp critical
        for (int j = 0; j < s.ndofs; ++j)
        {
            out.sl[j] += sl[j], out.curl[j] += cu[j];
        }
    }
    return out;
}

std::vector<cplx> evaluate_potential(const PotentialSpec& spec, const Space& s, const std::vector<cplx>& coeffs,
                                     const std::vector<Vec3>& points)
{
    const bool d2 = s.mesh->dim == 2;
    if (spec.kernel == KernelKind::Laplace)
    {
        return d2 ? evaluate(Laplace2{}, spec, s, coeffs, points) : evaluate(Laplace3{}, spec, s, coeffs, points);
    }
    return d2 ? evaluate(Helmholtz2(spec.k), spec, s, coeffs, points)
              : evaluate(Helmholtz3(spec.k), spec, s, coeffs, points);
}

} // namespace mesh_tools::bem

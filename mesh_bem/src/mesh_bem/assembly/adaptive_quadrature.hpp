#pragma once
// Adaptive quadrature of a cell for a target point near it (layer potentials off the
// surface): pieces of the reference cell closer to x than ~1.5 times their size are split
// (triangles in 4, segments in 2) up to max_depth; far pieces get a fixed rule whose order
// grows as the point comes closer. With x far away (distance > 4 diameters) this is
// exactly one fixed rule per cell: the "standard" quadrature of the fast evaluation.
#include <mesh_bem/geometry/cell.hpp>
#include <mesh_bem/quadrature/rules.hpp>

namespace mesh_tools::bem::detail
{

struct AdaptivePiece
{
    Vec2 a, b, c; // corners in the reference cell (segments: a, b)
    int depth;
};

// fn(xi, point geometry, weight including the Jacobian) for every quadrature point
template <class C, class PointFn>
void integrate_cell_adaptive(const CellGeo<C>& g, const Vec3& x, int max_depth, PointFn&& fn)
{
    using RefPiece = AdaptivePiece;
    const double h = g.diameter();
    RefPiece stack[512];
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
    while (top > 0)
    {
        const RefPiece p = stack[--top];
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
        const double size = h * std::pow(0.5, p.depth);
        if (dist < 1.5 * size && p.depth < max_depth && top + 4 < 512)
        {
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
        if constexpr (C::type == CellType::Seg2)
        {
            const auto& r = quad::gauss_legendre(n);
            const double len = p.b[0] - p.a[0];
            for (size_t i = 0; i < r.size(); ++i)
            {
                const Vec2 xi = vec2(p.a[0] + len * r.x[i], 0);
                const PointGeo q = g.eval(xi);
                fn(xi, q, r.w[i] * len * q.J);
            }
        }
        else
        {
            const auto& r = quad::triangle(2 * n - 1);
            const Vec2 e1 = p.b - p.a, e2 = p.c - p.a;
            const double det = std::abs(e1[0] * e2[1] - e1[1] * e2[0]);
            for (size_t i = 0; i < r.size(); ++i)
            {
                const Vec2 xi = p.a + r.x[i][0] * e1 + r.x[i][1] * e2;
                const PointGeo q = g.eval(xi);
                fn(xi, q, r.w[i] * det * q.J);
            }
        }
    }
}

} // namespace mesh_tools::bem::detail

#pragma once
// Reference-to-physical maps of the boundary cells. These are templates on purpose:
// they sit in the innermost quadrature loops and must inline completely.
#include <mesh_bem/mesh/mesh.hpp>

namespace mesh_tools::bem
{

// Geometry at one point of a cell.
struct PointGeo
{
    Vec3 x;       // physical point
    Vec3 n;       // unit normal (2D: in the xy-plane)
    double J = 0; // surface / line element |dx/dxi|
    Vec3 t[2];    // covariant tangents dx/dxi_i
    Vec3 g[2];    // contravariant basis: grad_Gamma u = sum_i d_i u * g[i]
};

struct Seg2
{
    static constexpr CellType type = CellType::Seg2;
    static constexpr int nv = 2;
    static constexpr int rdim = 1;
};
struct Tri3
{
    static constexpr CellType type = CellType::Tri3;
    static constexpr int nv = 3;
    static constexpr int rdim = 2;
};
struct Quad4
{
    static constexpr CellType type = CellType::Quad4;
    static constexpr int nv = 4;
    static constexpr int rdim = 2;
};

// reference coordinates of the cell vertices
inline Vec2 ref_vertex(CellType t, int k)
{
    static constexpr double tri[3][2] = {{0, 0}, {1, 0}, {0, 1}};
    static constexpr double quad[4][2] = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
    if (t == CellType::Seg2)
    {
        return vec2(double(k), 0);
    }
    if (t == CellType::Tri3)
    {
        return vec2(tri[k][0], tri[k][1]);
    }
    return vec2(quad[k][0], quad[k][1]);
}

template <class C> struct CellGeo
{
    Vec3 v[C::nv];
    // Segments and triangles are affine: tangents, normal, J and the contravariant basis are
    // the same at every point. prepare() computes them once; eval then only moves x.
    // (Bilinear quads are evaluated in full at every point.)
    PointGeo affine{};
    bool prepared = false;

    void prepare()
    {
        if constexpr (C::type != CellType::Quad4)
        {
            prepared = false;
            affine = eval(Vec2{});
            prepared = true;
        }
    }

    PointGeo eval(const Vec2& xi) const
    {
        if constexpr (C::type == CellType::Seg2)
        {
            if (prepared)
            {
                PointGeo p = affine;
                p.x = v[0] + xi[0] * p.t[0];
                return p;
            }
        }
        else if constexpr (C::type == CellType::Tri3)
        {
            if (prepared)
            {
                PointGeo p = affine;
                p.x = v[0] + xi[0] * p.t[0] + xi[1] * p.t[1];
                return p;
            }
        }
        PointGeo p;
        if constexpr (C::type == CellType::Seg2)
        {
            p.t[0] = v[1] - v[0];
            p.x = v[0] + xi[0] * p.t[0];
            p.J = norm(p.t[0]);
            p.n = vec3(p.t[0][1] / p.J, -p.t[0][0] / p.J, 0);
            p.g[0] = (1.0 / (p.J * p.J)) * p.t[0];
            return p;
        }
        else
        {
            if constexpr (C::type == CellType::Tri3)
            {
                p.t[0] = v[1] - v[0];
                p.t[1] = v[2] - v[0];
                p.x = v[0] + xi[0] * p.t[0] + xi[1] * p.t[1];
            }
            else
            {
                const double u = xi[0], w = xi[1];
                p.t[0] = (1 - w) * (v[1] - v[0]) + w * (v[2] - v[3]);
                p.t[1] = (1 - u) * (v[3] - v[0]) + u * (v[2] - v[1]);
                p.x = (1 - u) * (1 - w) * v[0] + u * (1 - w) * v[1] + u * w * v[2] + (1 - u) * w * v[3];
            }
            const Vec3 c = cross(p.t[0], p.t[1]);
            p.J = norm(c);
            p.n = (1.0 / p.J) * c;
            p.g[0] = (1.0 / p.J) * cross(p.t[1], p.n);
            p.g[1] = (1.0 / p.J) * cross(p.n, p.t[0]);
            return p;
        }
    }

    Vec3 center() const
    {
        Vec3 s{};
        for (int k = 0; k < C::nv; ++k)
        {
            s += v[k];
        }
        return (1.0 / C::nv) * s;
    }
    double diameter() const
    {
        double d = 0;
        for (int i = 0; i < C::nv; ++i)
        {
            for (int j = i + 1; j < C::nv; ++j)
            {
                d = std::max(d, norm(v[i] - v[j]));
            }
        }
        return d;
    }
};

template <class C> CellGeo<C> cell_geo(const Mesh& m, size_t c)
{
    CellGeo<C> g;
    for (int k = 0; k < C::nv; ++k)
    {
        g.v[k] = m.nodes[m.cells[c][k]];
    }
    g.prepare();
    return g;
}

} // namespace mesh_tools::bem

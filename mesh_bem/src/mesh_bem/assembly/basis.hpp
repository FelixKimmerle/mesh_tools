#pragma once
// Values of the local basis functions of a space at one point of a cell.
#include <mesh_bem/geometry/cell.hpp>
#include <mesh_bem/space/space.hpp>

namespace mesh_tools::bem
{

struct BasisAt
{
    int n = 0;
    double val[4]{}; // scalar spaces: values
    Vec3 vec[4]{};   // scalar spaces: surface curl (3D) / (du/ds, 0, 0) (2D); RWG: value
    double div[4]{}; // RWG: surface divergence
};

// local description of the basis on one cell
struct LocalBasis
{
    SpaceKind kind = SpaceKind::P0;
    int n = 0;
    int dof[4]{-1, -1, -1, -1};
    double sign[4]{};
};

inline LocalBasis local_basis(const Space& s, int slot)
{
    LocalBasis b;
    b.kind = s.kind;
    b.n = s.nlocal(slot);
    for (int j = 0; j < b.n; ++j)
    {
        b.dof[j] = s.dofs[slot][j];
        b.sign[j] = s.signs[slot][j];
    }
    return b;
}

template <class C> inline void eval_basis(const LocalBasis& lb, const Vec2& xi, const PointGeo& p, BasisAt& out)
{
    out.n = lb.n;
    if (lb.kind == SpaceKind::P0)
    {
        out.val[0] = 1.0;
        out.vec[0] = Vec3{};
        return;
    }
    if (lb.kind == SpaceKind::P1)
    {
        double N[4], dN[4][2];
        if constexpr (C::type == CellType::Seg2)
        {
            N[0] = 1 - xi[0], N[1] = xi[0];
            dN[0][0] = -1, dN[1][0] = 1;
            for (int j = 0; j < 2; ++j)
            {
                out.val[j] = lb.sign[j] * N[j];
                // 2D: the surface curl is the scalar du/ds (stored in the x slot so that
                // dot(vec_i, vec_j) is the product of the two derivatives)
                out.vec[j] = vec3(lb.sign[j] * dN[j][0] / p.J, 0, 0);
            }
            return;
        }
        else
        {
            if constexpr (C::type == CellType::Tri3)
            {
                N[0] = 1 - xi[0] - xi[1], N[1] = xi[0], N[2] = xi[1];
                dN[0][0] = -1, dN[0][1] = -1, dN[1][0] = 1, dN[1][1] = 0, dN[2][0] = 0, dN[2][1] = 1;
            }
            else
            {
                const double u = xi[0], w = xi[1];
                N[0] = (1 - u) * (1 - w), N[1] = u * (1 - w), N[2] = u * w, N[3] = (1 - u) * w;
                dN[0][0] = -(1 - w), dN[0][1] = -(1 - u);
                dN[1][0] = (1 - w), dN[1][1] = -u;
                dN[2][0] = w, dN[2][1] = u;
                dN[3][0] = -w, dN[3][1] = (1 - u);
            }
            for (int j = 0; j < C::nv; ++j)
            {
                out.val[j] = lb.sign[j] * N[j];
                const Vec3 grad = dN[j][0] * p.g[0] + dN[j][1] * p.g[1];
                out.vec[j] = lb.sign[j] * cross(grad, p.n); // surface curl
            }
            return;
        }
    }
    // RWG / RT0 with contravariant Piola: phi = (1/J) (phihat_0 t0 + phihat_1 t1)
    if constexpr (C::type != CellType::Seg2)
    {
        double ph[4][2];
        if constexpr (C::type == CellType::Tri3)
        {
            // local edge k runs from vertex k to k+1, opposite vertex (k+2)%3
            static constexpr double opp[3][2] = {{0, 1}, {0, 0}, {1, 0}};
            for (int k = 0; k < 3; ++k)
            {
                ph[k][0] = xi[0] - opp[k][0], ph[k][1] = xi[1] - opp[k][1];
            }
        }
        else
        {
            ph[0][0] = 0, ph[0][1] = xi[1] - 1;
            ph[1][0] = xi[0], ph[1][1] = 0;
            ph[2][0] = 0, ph[2][1] = xi[1];
            ph[3][0] = xi[0] - 1, ph[3][1] = 0;
        }
        const double divhat = (C::type == CellType::Tri3) ? 2.0 : 1.0;
        for (int k = 0; k < C::nv; ++k)
        {
            out.val[k] = 0;
            out.vec[k] = (lb.sign[k] / p.J) * (ph[k][0] * p.t[0] + ph[k][1] * p.t[1]);
            out.div[k] = lb.sign[k] * divhat / p.J;
        }
    }
}

} // namespace mesh_tools::bem

#include "polygon.hpp"

#include <cmath>
#include <numeric>

namespace mesh_tools
{

namespace
{

using Vec2 = std::array<double, 2>;

double cross(const Vec2& o, const Vec2& a, const Vec2& b)
{
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
}

// p inside or on the boundary of the counter-clockwise triangle (a, b, c).
bool in_triangle(const Vec2& p, const Vec2& a, const Vec2& b, const Vec2& c)
{
    return cross(a, b, p) >= 0.0 && cross(b, c, p) >= 0.0 && cross(c, a, p) >= 0.0;
}

std::vector<std::array<int, 3>> fan(int n)
{
    std::vector<std::array<int, 3>> tris;
    for (int i = 1; i + 1 < n; ++i)
    {
        tris.push_back({0, i, i + 1});
    }
    return tris;
}

} // namespace

std::vector<std::array<int, 3>> triangulate_polygon(std::span<const std::array<double, 3>> loop)
{
    const int n = static_cast<int>(loop.size());
    if (n < 3)
    {
        return {};
    }
    if (n == 3)
    {
        return {{0, 1, 2}};
    }

    // Newell normal: robust plane normal for (slightly) non-planar loops.
    double nx = 0.0, ny = 0.0, nz = 0.0;
    for (int i = 0; i < n; ++i)
    {
        const auto& a = loop[i];
        const auto& b = loop[(i + 1) % n];
        nx += (a[1] - b[1]) * (a[2] + b[2]);
        ny += (a[2] - b[2]) * (a[0] + b[0]);
        nz += (a[0] - b[0]) * (a[1] + b[1]);
    }
    const double len = std::sqrt(nx * nx + ny * ny + nz * nz);
    if (len == 0.0)
    {
        return fan(n);
    }

    // Project onto the plane by dropping the dominant normal axis; keep the
    // projected loop counter-clockwise so "convex corner" means cross > 0.
    const int drop = (std::abs(nx) >= std::abs(ny) && std::abs(nx) >= std::abs(nz)) ? 0
                     : (std::abs(ny) >= std::abs(nz))                               ? 1
                                                                                    : 2;
    const int u = (drop + 1) % 3, v = (drop + 2) % 3;
    const double sign = (drop == 0 ? nx : drop == 1 ? ny : nz) > 0.0 ? 1.0 : -1.0;
    std::vector<Vec2> p(n);
    for (int i = 0; i < n; ++i)
    {
        p[i] = {loop[i][u], sign * loop[i][v]};
    }

    std::vector<int> remaining(n);
    std::iota(remaining.begin(), remaining.end(), 0);
    std::vector<std::array<int, 3>> tris;
    tris.reserve(n - 2);

    int guard = 0;
    while (remaining.size() > 3 && guard < 2 * n * n)
    {
        ++guard;
        const int m = static_cast<int>(remaining.size());
        bool clipped = false;
        for (int k = 0; k < m; ++k)
        {
            const int ia = remaining[(k + m - 1) % m], ib = remaining[k], ic = remaining[(k + 1) % m];
            if (cross(p[ia], p[ib], p[ic]) <= 0.0)
            {
                continue; // reflex (or collinear) corner: not an ear
            }
            bool contains = false;
            for (int j : remaining)
            {
                if (j == ia || j == ib || j == ic)
                {
                    continue;
                }
                if (in_triangle(p[j], p[ia], p[ib], p[ic]))
                {
                    contains = true;
                    break;
                }
            }
            if (contains)
            {
                continue;
            }
            tris.push_back({ia, ib, ic});
            remaining.erase(remaining.begin() + k);
            clipped = true;
            break;
        }
        if (!clipped)
        {
            break; // self-intersecting or degenerate input: finish with a fan below
        }
    }

    if (remaining.size() == 3)
    {
        tris.push_back({remaining[0], remaining[1], remaining[2]});
    }
    else
    {
        for (size_t i = 1; i + 1 < remaining.size(); ++i)
        {
            tris.push_back({remaining[0], remaining[i], remaining[i + 1]});
        }
    }
    return tris;
}

} // namespace mesh_tools

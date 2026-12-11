#include "surface_generators.hpp"

#include "core/surface/surface_mesh.hpp"

#include <array>
#include <cmath>
#include <map>
#include <numbers>
#include <vector>

namespace mesh_tools::proc::gen
{

namespace
{

constexpr double pi = std::numbers::pi;

// Points and cells collected in cyclic order, all with the same domains.
struct Builder
{
    std::vector<Eigen::Vector3d> points;
    std::vector<CellLoop> cells;
    int inside = 1, outside = 0;

    void add(std::initializer_list<int64_t> nodes)
    {
        CellLoop l;
        l.num_nodes = static_cast<uint8_t>(nodes.size());
        std::copy(nodes.begin(), nodes.end(), l.nodes.begin());
        cells.push_back(l);
    }

    Mesh64 build() const
    {
        const std::vector<int32_t> dm(cells.size(), inside), dp(cells.size(), outside);
        return surface_mesh_from_loops(points, cells, dm, dp);
    }
};

void map_points(Mesh64& m, auto f)
{
    for (size_t i = 0; i + 2 < m.points.size(); i += 3)
    {
        const Eigen::Vector3d x = f(Eigen::Vector3d(m.points[i], m.points[i + 1], m.points[i + 2]));
        m.points[i] = x.x(), m.points[i + 1] = x.y(), m.points[i + 2] = x.z();
    }
}

// Outward normals: if the enclosed volume is negative, reverse the cells.
Mesh64 outward(Mesh64 m, int inside, int outside)
{
    if (enclosed_volume(m, inside) < 0)
    {
        m = flip_orientation(with_domains(m, outside, inside));
    }
    return m;
}

} // namespace

Mesh64 icosphere(double radius, int level, const Eigen::Vector3d& center, int inside, int outside)
{
    const double t = (1.0 + std::sqrt(5.0)) / 2.0;
    Builder b{.inside = inside, .outside = outside};
    const double p[12][3] = {{-1, t, 0},  {1, t, 0},  {-1, -t, 0}, {1, -t, 0}, {0, -1, t},  {0, 1, t},
                             {0, -1, -t}, {0, 1, -t}, {t, 0, -1},  {t, 0, 1},  {-t, 0, -1}, {-t, 0, 1}};
    for (const auto& q : p)
    {
        b.points.push_back(Eigen::Vector3d(q[0], q[1], q[2]).normalized());
    }
    const int f[20][3] = {{0, 11, 5},  {0, 5, 1},  {0, 1, 7},  {0, 7, 10}, {0, 10, 11}, {1, 5, 9}, {5, 11, 4},
                          {11, 10, 2}, {10, 7, 6}, {7, 1, 8},  {3, 9, 4},  {3, 4, 2},   {3, 2, 6}, {3, 6, 8},
                          {3, 8, 9},   {4, 9, 5},  {2, 4, 11}, {6, 2, 10}, {8, 6, 7},   {9, 8, 1}};
    for (const auto& q : f)
    {
        b.add({q[0], q[1], q[2]});
    }
    Mesh64 m = b.build();
    for (int l = 0; l < level; ++l)
    {
        m = refine_uniform(m);
        map_points(m, [](const Eigen::Vector3d& x) { return x.normalized(); });
    }
    map_points(m, [&](const Eigen::Vector3d& x) { return Eigen::Vector3d(radius * x + center); });
    return outward(std::move(m), inside, outside);
}

Mesh64 octasphere(double radius, int level, const Eigen::Vector3d& center, int inside, int outside)
{
    Builder b{.inside = inside, .outside = outside};
    const double p[6][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
    for (const auto& q : p)
    {
        b.points.emplace_back(q[0], q[1], q[2]);
    }
    const int f[8][3] = {{0, 2, 4}, {2, 1, 4}, {1, 3, 4}, {3, 0, 4}, {2, 0, 5}, {1, 2, 5}, {3, 1, 5}, {0, 3, 5}};
    for (const auto& q : f)
    {
        b.add({q[0], q[1], q[2]});
    }
    Mesh64 m = b.build();
    for (int l = 0; l < level; ++l)
    {
        m = refine_uniform(m);
        map_points(m, [](const Eigen::Vector3d& x) { return x.normalized(); });
    }
    map_points(m, [&](const Eigen::Vector3d& x) { return Eigen::Vector3d(radius * x + center); });
    return outward(std::move(m), inside, outside);
}

Mesh64 box(const Eigen::Vector3d& lo, const Eigen::Vector3d& hi, int nx, int ny, int nz, bool triangles, int inside,
           int outside)
{
    Builder b{.inside = inside, .outside = outside};
    std::map<std::array<int, 3>, int64_t> ids;
    const int n[3] = {nx, ny, nz};
    auto node = [&](std::array<int, 3> g) {
        auto it = ids.find(g);
        if (it != ids.end())
        {
            return it->second;
        }
        Eigen::Vector3d x;
        for (int k = 0; k < 3; ++k)
        {
            x[k] = lo[k] + (hi[k] - lo[k]) * double(g[k]) / n[k];
        }
        const int64_t id = static_cast<int64_t>(b.points.size());
        b.points.push_back(x);
        ids.emplace(g, id);
        return id;
    };
    // faces: axis a fixed at 0 or n[a]; (b, c) the other axes, right-handed with a, so the loop
    // (0,0) (1,0) (1,1) (0,1) has normal +e_a: outward on side 1, reversed on side 0
    for (int a = 0; a < 3; ++a)
    {
        for (int side = 0; side < 2; ++side)
        {
            const int ab = (a + 1) % 3, ac = (a + 2) % 3;
            for (int i = 0; i < n[ab]; ++i)
            {
                for (int j = 0; j < n[ac]; ++j)
                {
                    auto g = [&](int di, int dj) {
                        std::array<int, 3> q{};
                        q[a] = side ? n[a] : 0;
                        q[ab] = i + di;
                        q[ac] = j + dj;
                        return node(q);
                    };
                    std::array<int64_t, 4> v = {g(0, 0), g(1, 0), g(1, 1), g(0, 1)};
                    if (!side)
                    {
                        std::swap(v[1], v[3]);
                    }
                    if (triangles)
                    {
                        b.add({v[0], v[1], v[2]});
                        b.add({v[0], v[2], v[3]});
                    }
                    else
                    {
                        b.add({v[0], v[1], v[2], v[3]});
                    }
                }
            }
        }
    }
    return b.build();
}

Mesh64 cubesphere(double radius, int n, bool mixed, const Eigen::Vector3d& center, int inside, int outside)
{
    Mesh64 m = box(Eigen::Vector3d(-1, -1, -1), Eigen::Vector3d(1, 1, 1), n, n, n, false, inside, outside);
    map_points(m, [&](const Eigen::Vector3d& x) { return Eigen::Vector3d(radius * x.normalized() + center); });
    if (!mixed)
    {
        return m;
    }
    Builder b{.inside = inside, .outside = outside};
    for (size_t i = 0; i + 2 < m.points.size(); i += 3)
    {
        b.points.emplace_back(m.points[i], m.points[i + 1], m.points[i + 2]);
    }
    const auto cells = surface_cells(m);
    for (size_t c = 0; c < cells.size(); ++c)
    {
        const auto& v = cells[c].second.nodes;
        if (c % 2)
        {
            b.add({v[0], v[1], v[2]});
            b.add({v[0], v[2], v[3]});
        }
        else
        {
            b.add({v[0], v[1], v[2], v[3]});
        }
    }
    return b.build();
}

Mesh64 torus(double R, double r, int nu, int nv, bool triangles, const Eigen::Vector3d& center, int inside, int outside)
{
    Builder b{.inside = inside, .outside = outside};
    for (int i = 0; i < nu; ++i)
    {
        for (int j = 0; j < nv; ++j)
        {
            const double u = 2 * pi * i / nu, v = 2 * pi * j / nv;
            b.points.push_back(center + Eigen::Vector3d((R + r * std::cos(v)) * std::cos(u),
                                                        (R + r * std::cos(v)) * std::sin(u), r * std::sin(v)));
        }
    }
    auto id = [&](int i, int j) { return int64_t(((i + nu) % nu) * nv + (j + nv) % nv); };
    for (int i = 0; i < nu; ++i)
    {
        for (int j = 0; j < nv; ++j)
        {
            // d/du x d/dv points outward for this parametrisation
            const std::array<int64_t, 4> q = {id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)};
            if (triangles)
            {
                b.add({q[0], q[1], q[2]});
                b.add({q[0], q[2], q[3]});
            }
            else
            {
                b.add({q[0], q[1], q[2], q[3]});
            }
        }
    }
    return outward(b.build(), inside, outside);
}

Mesh64 uv_sphere(int longitude, int latitude, double radius, const Eigen::Vector3d& center, int inside, int outside)
{
    Builder b{.inside = inside, .outside = outside};
    const int nu = std::max(longitude, 3), nv = std::max(latitude, 2);
    for (int i = 1; i < nv; ++i) // rings between the poles
    {
        const double theta = pi * i / nv;
        for (int j = 0; j < nu; ++j)
        {
            const double phi = 2 * pi * j / nu;
            b.points.push_back(center + radius * Eigen::Vector3d(std::sin(theta) * std::cos(phi),
                                                                 std::sin(theta) * std::sin(phi), std::cos(theta)));
        }
    }
    const int64_t north = int64_t(b.points.size());
    b.points.push_back(center + Eigen::Vector3d(0, 0, radius));
    const int64_t south = int64_t(b.points.size());
    b.points.push_back(center + Eigen::Vector3d(0, 0, -radius));
    auto id = [&](int ring, int j) { return int64_t(ring * nu + (j + nu) % nu); };
    for (int i = 0; i + 1 < nv - 1; ++i)
    {
        for (int j = 0; j < nu; ++j)
        {
            b.add({id(i, j), id(i + 1, j), id(i, j + 1)});
            b.add({id(i, j + 1), id(i + 1, j), id(i + 1, j + 1)});
        }
    }
    for (int j = 0; j < nu; ++j)
    {
        b.add({id(0, j), id(0, j + 1), north});
        b.add({id(nv - 2, j), south, id(nv - 2, j + 1)});
    }
    return outward(b.build(), inside, outside);
}

Mesh64 circle(double radius, int n, const Eigen::Vector3d& center, int inside, int outside)
{
    Builder b{.inside = inside, .outside = outside};
    for (int i = 0; i < n; ++i)
    {
        const double a = 2 * pi * i / n;
        b.points.push_back(center + Eigen::Vector3d(radius * std::cos(a), radius * std::sin(a), 0));
    }
    for (int i = 0; i < n; ++i)
    {
        b.add({i, (i + 1) % n});
    }
    return b.build();
}

Mesh64 annulus(double r_outer, double r_inner, int n_outer, int n_inner, const Eigen::Vector3d& center, int inside,
               int outside, int hole)
{
    const Mesh64 outer = circle(r_outer, n_outer, center, inside, outside);
    // inner circle: the normal points out of the conductor, i.e. into the hole
    const Mesh64 inner = flip_orientation(circle(r_inner, n_inner, center, hole, inside));
    return merge(outer, inner);
}

Mesh64 rectangle(const Eigen::Vector3d& lo, const Eigen::Vector3d& hi, int nx, int ny, int inside, int outside)
{
    Builder b{.inside = inside, .outside = outside};
    const Eigen::Vector3d c[4] = {Eigen::Vector3d(lo.x(), lo.y(), 0), Eigen::Vector3d(hi.x(), lo.y(), 0),
                                  Eigen::Vector3d(hi.x(), hi.y(), 0), Eigen::Vector3d(lo.x(), hi.y(), 0)};
    const int ns[4] = {std::max(nx, 1), std::max(ny, 1), std::max(nx, 1), std::max(ny, 1)};
    for (int s = 0; s < 4; ++s)
    {
        for (int i = 0; i < ns[s]; ++i)
        {
            b.points.push_back(c[s] + (double(i) / ns[s]) * (c[(s + 1) % 4] - c[s]));
        }
    }
    const int64_t n = static_cast<int64_t>(b.points.size());
    for (int64_t i = 0; i < n; ++i)
    {
        b.add({i, (i + 1) % n});
    }
    return b.build();
}

} // namespace mesh_tools::proc::gen

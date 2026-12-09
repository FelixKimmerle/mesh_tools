#include "generators.hpp"

#include <algorithm>
#include <map>

namespace mesh_tools::bem::gen
{

Mesh icosphere(double radius, int level, Vec3 center, int inside, int outside)
{
    const double t = (1.0 + std::sqrt(5.0)) / 2.0;
    Mesh m;
    m.dim = 3;
    const double p[12][3] = {{-1, t, 0},  {1, t, 0},  {-1, -t, 0}, {1, -t, 0}, {0, -1, t},  {0, 1, t},
                             {0, -1, -t}, {0, 1, -t}, {t, 0, -1},  {t, 0, 1},  {-t, 0, -1}, {-t, 0, 1}};
    for (auto& q : p)
    {
        m.nodes.push_back(normalized(vec3(q[0], q[1], q[2])));
    }
    const int f[20][3] = {{0, 11, 5},  {0, 5, 1},  {0, 1, 7},  {0, 7, 10}, {0, 10, 11}, {1, 5, 9}, {5, 11, 4},
                          {11, 10, 2}, {10, 7, 6}, {7, 1, 8},  {3, 9, 4},  {3, 4, 2},   {3, 2, 6}, {3, 6, 8},
                          {3, 8, 9},   {4, 9, 5},  {2, 4, 11}, {6, 2, 10}, {8, 6, 7},   {9, 8, 1}};
    for (auto& q : f)
    {
        m.add_cell(CellType::Tri3, {q[0], q[1], q[2], -1}, inside, outside);
    }
    for (int l = 0; l < level; ++l)
    {
        m = refine_uniform(m);
        for (auto& x : m.nodes)
        {
            x = normalized(x);
        }
    }
    for (auto& x : m.nodes)
    {
        x = radius * x + center;
    }
    if (enclosed_volume(m, inside) < 0)
    {
        m = flip_orientation(with_domains(m, outside, inside));
    }
    return m;
}

Mesh box(Vec3 lo, Vec3 hi, int nx, int ny, int nz, bool triangles, int inside, int outside)
{
    Mesh m;
    m.dim = 3;
    std::map<std::array<int, 3>, int> ids;
    const int n[3] = {nx, ny, nz};
    auto node = [&](std::array<int, 3> g) {
        auto it = ids.find(g);
        if (it != ids.end())
        {
            return it->second;
        }
        Vec3 x;
        for (int k = 0; k < 3; ++k)
        {
            x[k] = lo[k] + (hi[k] - lo[k]) * double(g[k]) / n[k];
        }
        const int id = int(m.nodes.size());
        m.nodes.push_back(x);
        ids.emplace(g, id);
        return id;
    };
    // faces: axis a fixed at 0 or n[a]; (b, c) the other axes, oriented outward
    for (int a = 0; a < 3; ++a)
    {
        for (int side = 0; side < 2; ++side)
        {
            const int b = (a + 1) % 3, c = (a + 2) % 3;
            for (int i = 0; i < n[b]; ++i)
            {
                for (int j = 0; j < n[c]; ++j)
                {
                    auto g = [&](int di, int dj) {
                        std::array<int, 3> q{};
                        q[a] = side ? n[a] : 0;
                        q[b] = i + di;
                        q[c] = j + dj;
                        return node(q);
                    };
                    // (b,c) is right-handed with a, so b x c = +e_a: outward on side 1
                    std::array<int, 4> v = {g(0, 0), g(1, 0), g(1, 1), g(0, 1)};
                    if (!side)
                    {
                        std::swap(v[1], v[3]);
                    }
                    if (triangles)
                    {
                        m.add_cell(CellType::Tri3, {v[0], v[1], v[2], -1}, inside, outside);
                        m.add_cell(CellType::Tri3, {v[0], v[2], v[3], -1}, inside, outside);
                    }
                    else
                    {
                        m.add_cell(CellType::Quad4, v, inside, outside);
                    }
                }
            }
        }
    }
    return m;
}

Mesh cubesphere(double radius, int n, bool mixed, Vec3 center, int inside, int outside)
{
    Mesh m = box(vec3(-1, -1, -1), vec3(1, 1, 1), n, n, n, false, inside, outside);
    for (auto& x : m.nodes)
    {
        x = radius * normalized(x) + center;
    }
    if (mixed)
    {
        Mesh r;
        r.dim = 3;
        r.nodes = m.nodes;
        for (size_t c = 0; c < m.num_cells(); ++c)
        {
            const auto& v = m.cells[c];
            if (c % 2)
            {
                r.add_cell(CellType::Tri3, {v[0], v[1], v[2], -1}, inside, outside);
                r.add_cell(CellType::Tri3, {v[0], v[2], v[3], -1}, inside, outside);
            }
            else
            {
                r.add_cell(CellType::Quad4, v, inside, outside);
            }
        }
        m = r;
    }
    return m;
}

Mesh torus(double R, double r, int nu, int nv, bool triangles, Vec3 center, int inside, int outside)
{
    Mesh m;
    m.dim = 3;
    for (int i = 0; i < nu; ++i)
    {
        for (int j = 0; j < nv; ++j)
        {
            const double u = 2 * pi * i / nu, v = 2 * pi * j / nv;
            m.nodes.push_back(center + vec3((R + r * std::cos(v)) * std::cos(u), (R + r * std::cos(v)) * std::sin(u),
                                            r * std::sin(v)));
        }
    }
    auto id = [&](int i, int j) { return ((i + nu) % nu) * nv + (j + nv) % nv; };
    for (int i = 0; i < nu; ++i)
    {
        for (int j = 0; j < nv; ++j)
        {
            // d/du x d/dv points outward for this parametrisation
            std::array<int, 4> q = {id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)};
            if (triangles)
            {
                m.add_cell(CellType::Tri3, {q[0], q[1], q[2], -1}, inside, outside);
                m.add_cell(CellType::Tri3, {q[0], q[2], q[3], -1}, inside, outside);
            }
            else
            {
                m.add_cell(CellType::Quad4, q, inside, outside);
            }
        }
    }
    if (enclosed_volume(m, inside) < 0)
    {
        m = flip_orientation(with_domains(m, outside, inside));
    }
    return m;
}

Mesh circle(double radius, int n, Vec3 center, int inside, int outside)
{
    Mesh m;
    m.dim = 2;
    for (int i = 0; i < n; ++i)
    {
        const double a = 2 * pi * i / n;
        m.nodes.push_back(center + vec3(radius * std::cos(a), radius * std::sin(a), 0));
    }
    for (int i = 0; i < n; ++i)
    {
        m.add_cell(CellType::Seg2, {i, (i + 1) % n, -1, -1}, inside, outside);
    }
    return m;
}

Mesh annulus(double r_outer, double r_inner, int n_outer, int n_inner, Vec3 center, int inside, int outside, int hole)
{
    Mesh outer = circle(r_outer, n_outer, center, inside, outside);
    // inner circle: normal must point out of the conductor, i.e. into the hole
    Mesh inner = flip_orientation(circle(r_inner, n_inner, center, hole, inside));
    return merge(outer, inner);
}

Mesh rectangle(Vec3 lo, Vec3 hi, int nx, int ny, int inside, int outside)
{
    Mesh m;
    m.dim = 2;
    const Vec3 c[4] = {lo, vec3(hi[0], lo[1], 0), vec3(hi[0], hi[1], 0), vec3(lo[0], hi[1], 0)};
    const int ns[4] = {nx, ny, nx, ny};
    for (int s = 0; s < 4; ++s)
    {
        for (int i = 0; i < ns[s]; ++i)
        {
            m.nodes.push_back(c[s] + (double(i) / ns[s]) * (c[(s + 1) % 4] - c[s]));
        }
    }
    const int n = int(m.nodes.size());
    for (int i = 0; i < n; ++i)
    {
        m.add_cell(CellType::Seg2, {i, (i + 1) % n, -1, -1}, inside, outside);
    }
    return m;
}

} // namespace mesh_tools::bem::gen

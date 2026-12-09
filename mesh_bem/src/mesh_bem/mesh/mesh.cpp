#include "mesh.hpp"

#include <algorithm>
#include <map>
#include <set>

namespace mesh_tools::bem
{

std::vector<int> Mesh::domains() const
{
    std::set<int> s(dom_minus.begin(), dom_minus.end());
    s.insert(dom_plus.begin(), dom_plus.end());
    return {s.begin(), s.end()};
}

std::vector<std::pair<int, int>> Mesh::boundary_of(int domain) const
{
    std::vector<std::pair<int, int>> r;
    for (size_t c = 0; c < num_cells(); ++c)
    {
        if (dom_minus[c] == domain)
        {
            r.push_back({int(c), +1});
        }
        else if (dom_plus[c] == domain)
        {
            r.push_back({int(c), -1});
        }
    }
    return r;
}

void Mesh::validate() const
{
    MESH_BEM_CHECK(dim == 2 || dim == 3, "mesh dim must be 2 or 3");
    MESH_BEM_CHECK(types.size() == cells.size() && dom_minus.size() == cells.size() && dom_plus.size() == cells.size(),
                "inconsistent cell arrays");
    for (size_t c = 0; c < cells.size(); ++c)
    {
        MESH_BEM_CHECK((dim == 2) == (types[c] == CellType::Seg2), "2D meshes need segments, 3D meshes triangles/quads");
        for (int k = 0; k < nverts(c); ++k)
        {
            MESH_BEM_CHECK(cells[c][k] >= 0 && size_t(cells[c][k]) < nodes.size(), "node index out of range");
        }
        MESH_BEM_CHECK(dom_minus[c] != dom_plus[c], "a cell must separate two different domains");
    }
}

Vec3 cell_center(const Mesh& m, size_t c)
{
    Vec3 s{};
    const int n = m.nverts(c);
    for (int k = 0; k < n; ++k)
    {
        s += m.nodes[m.cells[c][k]];
    }
    return (1.0 / n) * s;
}

double cell_diameter(const Mesh& m, size_t c)
{
    double d = 0;
    const int n = m.nverts(c);
    for (int i = 0; i < n; ++i)
    {
        for (int j = i + 1; j < n; ++j)
        {
            d = std::max(d, norm(m.nodes[m.cells[c][i]] - m.nodes[m.cells[c][j]]));
        }
    }
    return d;
}

static Vec3 quad_dxdu(const Vec3* p, double, double v)
{
    return (1 - v) * (p[1] - p[0]) + v * (p[2] - p[3]);
}
static Vec3 quad_dxdv(const Vec3* p, double u, double)
{
    return (1 - u) * (p[3] - p[0]) + u * (p[2] - p[1]);
}

double cell_measure(const Mesh& m, size_t c)
{
    const auto& v = m.cells[c];
    switch (m.types[c])
    {
    case CellType::Seg2:
        return norm(m.nodes[v[1]] - m.nodes[v[0]]);
    case CellType::Tri3:
        return 0.5 * norm(cross(m.nodes[v[1]] - m.nodes[v[0]], m.nodes[v[2]] - m.nodes[v[0]]));
    case CellType::Quad4: {
        const Vec3 p[4] = {m.nodes[v[0]], m.nodes[v[1]], m.nodes[v[2]], m.nodes[v[3]]};
        const double g[3] = {0.1127016653792583, 0.5, 0.8872983346207417};
        const double w[3] = {5.0 / 18, 8.0 / 18, 5.0 / 18};
        double a = 0;
        for (int i = 0; i < 3; ++i)
        {
            for (int j = 0; j < 3; ++j)
            {
                a += w[i] * w[j] * norm(cross(quad_dxdu(p, g[i], g[j]), quad_dxdv(p, g[i], g[j])));
            }
        }
        return a;
    }
    }
    return 0;
}

Vec3 cell_normal(const Mesh& m, size_t c)
{
    const auto& v = m.cells[c];
    switch (m.types[c])
    {
    case CellType::Seg2: {
        const Vec3 t = m.nodes[v[1]] - m.nodes[v[0]];
        return normalized(vec3(t[1], -t[0], 0));
    }
    case CellType::Tri3:
        return normalized(cross(m.nodes[v[1]] - m.nodes[v[0]], m.nodes[v[2]] - m.nodes[v[0]]));
    case CellType::Quad4: {
        const Vec3 p[4] = {m.nodes[v[0]], m.nodes[v[1]], m.nodes[v[2]], m.nodes[v[3]]};
        return normalized(cross(quad_dxdu(p, 0.5, 0.5), quad_dxdv(p, 0.5, 0.5)));
    }
    }
    return {};
}

double total_measure(const Mesh& m)
{
    double s = 0;
    for (size_t c = 0; c < m.num_cells(); ++c)
    {
        s += cell_measure(m, c);
    }
    return s;
}

double enclosed_volume(const Mesh& m, int domain)
{
    // divergence theorem with F = x/dim: V = 1/dim * sum int x.n
    double vol = 0;
    for (auto [c, sgn] : m.boundary_of(domain))
    {
        vol += sgn * dot(cell_center(m, c), cell_normal(m, c)) * cell_measure(m, c) / m.dim;
    }
    return vol;
}

Mesh flip_orientation(const Mesh& m)
{
    Mesh r = m;
    for (size_t c = 0; c < r.num_cells(); ++c)
    {
        auto& v = r.cells[c];
        if (r.types[c] == CellType::Seg2)
        {
            std::swap(v[0], v[1]);
        }
        else if (r.types[c] == CellType::Tri3)
        {
            std::swap(v[1], v[2]);
        }
        else
        {
            std::swap(v[1], v[3]);
        }
        std::swap(r.dom_minus[c], r.dom_plus[c]);
    }
    return r;
}

Mesh merge(const Mesh& a, const Mesh& b)
{
    MESH_BEM_CHECK(a.dim == b.dim || a.num_cells() == 0 || b.num_cells() == 0, "cannot merge 2D and 3D meshes");
    Mesh r = a;
    if (a.num_cells() == 0)
    {
        r.dim = b.dim;
    }
    const int off = int(a.nodes.size());
    r.nodes.insert(r.nodes.end(), b.nodes.begin(), b.nodes.end());
    for (size_t c = 0; c < b.num_cells(); ++c)
    {
        auto v = b.cells[c];
        for (int k = 0; k < b.nverts(c); ++k)
        {
            v[k] += off;
        }
        r.add_cell(b.types[c], v, b.dom_minus[c], b.dom_plus[c]);
    }
    return r;
}

Mesh transformed(const Mesh& m, double scale, Vec3 shift)
{
    Mesh r = m;
    for (auto& p : r.nodes)
    {
        p = scale * p + shift;
    }
    return r;
}

Mesh with_domains(const Mesh& m, int dminus, int dplus)
{
    Mesh r = m;
    std::fill(r.dom_minus.begin(), r.dom_minus.end(), dminus);
    std::fill(r.dom_plus.begin(), r.dom_plus.end(), dplus);
    return r;
}

Mesh refine_uniform(const Mesh& m)
{
    Mesh r;
    r.dim = m.dim;
    r.nodes = m.nodes;
    std::map<std::pair<int, int>, int> mid;
    auto midpoint = [&](int a, int b) {
        auto key = std::minmax(a, b);
        auto it = mid.find(key);
        if (it != mid.end())
        {
            return it->second;
        }
        const int id = int(r.nodes.size());
        r.nodes.push_back(0.5 * (m.nodes[a] + m.nodes[b]));
        mid.emplace(key, id);
        return id;
    };
    for (size_t c = 0; c < m.num_cells(); ++c)
    {
        const auto& v = m.cells[c];
        const int dm = m.dom_minus[c], dp = m.dom_plus[c];
        if (m.types[c] == CellType::Seg2)
        {
            const int a = midpoint(v[0], v[1]);
            r.add_cell(CellType::Seg2, {v[0], a, -1, -1}, dm, dp);
            r.add_cell(CellType::Seg2, {a, v[1], -1, -1}, dm, dp);
        }
        else if (m.types[c] == CellType::Tri3)
        {
            const int a = midpoint(v[0], v[1]), b = midpoint(v[1], v[2]), d = midpoint(v[2], v[0]);
            r.add_cell(CellType::Tri3, {v[0], a, d, -1}, dm, dp);
            r.add_cell(CellType::Tri3, {a, v[1], b, -1}, dm, dp);
            r.add_cell(CellType::Tri3, {d, b, v[2], -1}, dm, dp);
            r.add_cell(CellType::Tri3, {a, b, d, -1}, dm, dp);
        }
        else
        {
            const int a = midpoint(v[0], v[1]), b = midpoint(v[1], v[2]), d = midpoint(v[2], v[3]),
                      e = midpoint(v[3], v[0]);
            const int ctr = int(r.nodes.size());
            r.nodes.push_back(cell_center(m, c));
            r.add_cell(CellType::Quad4, {v[0], a, ctr, e}, dm, dp);
            r.add_cell(CellType::Quad4, {a, v[1], b, ctr}, dm, dp);
            r.add_cell(CellType::Quad4, {ctr, b, v[2], d}, dm, dp);
            r.add_cell(CellType::Quad4, {e, ctr, d, v[3]}, dm, dp);
        }
    }
    return r;
}

Mesh triangulated(const Mesh& m)
{
    Mesh r;
    r.dim = m.dim;
    r.nodes = m.nodes;
    for (size_t c = 0; c < m.num_cells(); ++c)
    {
        const auto& v = m.cells[c];
        if (m.types[c] == CellType::Quad4)
        {
            r.add_cell(CellType::Tri3, {v[0], v[1], v[2], -1}, m.dom_minus[c], m.dom_plus[c]);
            r.add_cell(CellType::Tri3, {v[0], v[2], v[3], -1}, m.dom_minus[c], m.dom_plus[c]);
        }
        else
        {
            r.add_cell(m.types[c], v, m.dom_minus[c], m.dom_plus[c]);
        }
    }
    return r;
}

} // namespace mesh_tools::bem

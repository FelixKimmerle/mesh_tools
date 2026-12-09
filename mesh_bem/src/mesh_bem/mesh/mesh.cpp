#include "mesh.hpp"

#include "proc_bridge.hpp"

#include "core/surface/surface_mesh.hpp"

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
        MESH_BEM_CHECK((dim == 2) == (types[c] == CellType::Seg2),
                       "2D meshes need segments, 3D meshes triangles/quads");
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

// The per-cell geometry is mesh_proc's, on the points of the cell (no mesh conversion: these
// are called per cell in the solvers).
namespace
{
std::span<const Eigen::Vector3d> cell_points(const Mesh& m, size_t c, std::array<Eigen::Vector3d, 4>& buf)
{
    const int n = m.nverts(c);
    for (int k = 0; k < n; ++k)
    {
        const Vec3& p = m.nodes[m.cells[c][k]];
        buf[k] = Eigen::Vector3d(p[0], p[1], p[2]);
    }
    return {buf.data(), size_t(n)};
}
} // namespace

double cell_diameter(const Mesh& m, size_t c)
{
    std::array<Eigen::Vector3d, 4> buf;
    return proc::loop_diameter(cell_points(m, c, buf));
}

double cell_measure(const Mesh& m, size_t c)
{
    std::array<Eigen::Vector3d, 4> buf;
    return proc::loop_measure(cell_points(m, c, buf));
}

Vec3 cell_normal(const Mesh& m, size_t c)
{
    std::array<Eigen::Vector3d, 4> buf;
    const Eigen::Vector3d n = proc::loop_normal(cell_points(m, c, buf));
    return vec3(n.x(), n.y(), n.z());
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

// Whole-mesh operations: mesh_proc's, through the bridge.

double enclosed_volume(const Mesh& m, int domain)
{
    return proc::enclosed_volume(to_mesh64(m), domain);
}

Mesh flip_orientation(const Mesh& m)
{
    return from_mesh64(proc::flip_orientation(to_mesh64(m)));
}

Mesh merge(const Mesh& a, const Mesh& b)
{
    if (a.num_cells() == 0)
    {
        return b;
    }
    if (b.num_cells() == 0)
    {
        return a;
    }
    MESH_BEM_CHECK(a.dim == b.dim, "cannot merge 2D and 3D meshes");
    return from_mesh64(proc::merge(to_mesh64(a), to_mesh64(b)));
}

Mesh transformed(const Mesh& m, double scale, Vec3 shift)
{
    return from_mesh64(proc::transformed(to_mesh64(m), scale, Eigen::Vector3d(shift[0], shift[1], shift[2])));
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
    return from_mesh64(proc::refine_uniform(to_mesh64(m)));
}

} // namespace mesh_tools::bem

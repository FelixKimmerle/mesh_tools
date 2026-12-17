#include "bodies.hpp"

#include "core/surface/surface_mesh.hpp"

#include <Eigen/Dense>

#include <cmath>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>

namespace mesh_tools::proc
{

namespace
{
Eigen::Vector3d point(const Mesh64& m, int64_t v)
{
    return {m.points[3 * v], m.points[3 * v + 1], m.points[3 * v + 2]};
}

// the triangles of a cell loop (quads split along 0-2)
template <class F> void for_triangles(const CellLoop& l, F&& f)
{
    f(l.nodes[0], l.nodes[1], l.nodes[2]);
    if (l.num_nodes == 4)
    {
        f(l.nodes[0], l.nodes[2], l.nodes[3]);
    }
}

// solid angle of the triangle (a, b, c) seen from x, over 4 pi (Van Oosterom & Strackee 1983)
double winding_part(const Eigen::Vector3d& x, const Eigen::Vector3d& a, const Eigen::Vector3d& b,
                    const Eigen::Vector3d& c)
{
    const Eigen::Vector3d p = a - x, q = b - x, r = c - x;
    const double lp = p.norm(), lq = q.norm(), lr = r.norm();
    const double det = p.dot(q.cross(r));
    const double den = lp * lq * lr + p.dot(q) * lr + q.dot(r) * lp + r.dot(p) * lq;
    return 2.0 * std::atan2(det, den) / (4.0 * std::numbers::pi);
}
} // namespace

SolidBodies solid_bodies(const Mesh64& m, const SurfaceTopology& t)
{
    if (t.dim != 3)
    {
        throw std::runtime_error("solid_bodies: needs a surface of triangles / quads");
    }
    if (!t.boundary_edges.empty() || !t.nonmanifold_edges.empty() || !t.consistently_oriented)
    {
        throw std::runtime_error("solid_bodies: every component must be closed, edge-manifold and consistently "
                                 "oriented (" +
                                 std::to_string(t.boundary_edges.size()) + " boundary, " +
                                 std::to_string(t.nonmanifold_edges.size()) + " non-manifold edges)");
    }
    const int nc = t.num_components;
    SolidBodies b;
    b.component_volume.assign(nc, 0.0);
    std::vector<int64_t> probe(nc, -1); // one node of every component
    for (size_t c = 0; c < t.num_cells(); ++c)
    {
        const int comp = int(t.component[c]);
        if (probe[comp] < 0)
        {
            probe[comp] = t.loops[c].nodes[0];
        }
        for_triangles(t.loops[c], [&](int64_t i, int64_t j, int64_t k) {
            b.component_volume[comp] += point(m, i).dot(point(m, j).cross(point(m, k))) / 6.0;
        });
    }
    // enclosure: winding number of the probe of component a with respect to component d
    std::vector<std::vector<double>> w(nc, std::vector<double>(nc, 0.0));
    for (size_t c = 0; c < t.num_cells(); ++c)
    {
        const int d = int(t.component[c]);
        for_triangles(t.loops[c], [&](int64_t i, int64_t j, int64_t k) {
            const Eigen::Vector3d A = point(m, i), B = point(m, j), C = point(m, k);
            for (int a = 0; a < nc; ++a)
            {
                if (a != d)
                {
                    w[a][d] += winding_part(point(m, probe[a]), A, B, C);
                }
            }
        });
    }
    b.depth_of_component.assign(nc, 0);
    b.parent_of_component.assign(nc, -1);
    for (int a = 0; a < nc; ++a)
    {
        for (int d = 0; d < nc; ++d)
        {
            if (a != d && std::abs(w[a][d]) > 0.5)
            {
                ++b.depth_of_component[a];
            }
        }
    }
    for (int a = 0; a < nc; ++a)
    {
        for (int d = 0; d < nc; ++d)
        {
            // the innermost enclosing component is the enclosing one with the largest depth
            if (a != d && std::abs(w[a][d]) > 0.5 &&
                (b.parent_of_component[a] < 0 ||
                 b.depth_of_component[d] > b.depth_of_component[b.parent_of_component[a]]))
            {
                b.parent_of_component[a] = d;
            }
        }
    }
    b.component_flipped.assign(nc, false);
    b.body_of_component.assign(nc, -1);
    for (int a = 0; a < nc; ++a)
    {
        const bool outer = b.depth_of_component[a] % 2 == 0;
        b.component_flipped[a] = outer ? b.component_volume[a] < 0 : b.component_volume[a] > 0;
        if (outer)
        {
            b.body_of_component[a] = b.num_bodies++;
            b.outer_component.push_back(a);
        }
    }
    b.body_volume.assign(b.num_bodies, 0.0);
    b.body_parent.assign(b.num_bodies, -1);
    for (int a = 0; a < nc; ++a)
    {
        if (b.depth_of_component[a] % 2 == 1)
        {
            b.body_of_component[a] = b.body_of_component[b.parent_of_component[a]];
        }
    }
    for (int a = 0; a < nc; ++a)
    {
        const int body = b.body_of_component[a];
        const bool outer = b.depth_of_component[a] % 2 == 0;
        b.body_volume[body] += (outer ? 1.0 : -1.0) * std::abs(b.component_volume[a]);
        if (outer && b.parent_of_component[a] >= 0)
        {
            b.body_parent[body] = b.body_of_component[b.parent_of_component[a]];
        }
    }
    b.body_of_cell.resize(t.num_cells());
    for (size_t c = 0; c < t.num_cells(); ++c)
    {
        b.body_of_cell[c] = b.body_of_component[t.component[c]];
    }
    return b;
}

Mesh64 orient_solids(const Mesh64& mesh, const SurfaceTopology& t, const SolidBodies& b)
{
    const size_t n = t.num_cells();
    const auto flip = std::make_unique<bool[]>(n); // std::vector<bool> has no contiguous storage
    std::vector<int32_t> dm(n), dp(n, 0);
    for (size_t c = 0; c < n; ++c)
    {
        flip[c] = b.component_flipped[t.component[c]];
        dm[c] = b.body_of_cell[c] + 1;
    }
    return reoriented(mesh, std::span<const bool>(flip.get(), n), dm, dp);
}

} // namespace mesh_tools::proc

#include "cohomology.hpp"

#include <mesh_bem/mesh/proc_bridge.hpp>

namespace mesh_tools::bem
{

namespace
{
std::vector<Eigen::Vector3d> to_eigen(const std::vector<Vec3>& v)
{
    std::vector<Eigen::Vector3d> out;
    out.reserve(v.size());
    for (const auto& p : v)
    {
        out.emplace_back(p[0], p[1], p[2]);
    }
    return out;
}
} // namespace

SurfaceCohomology surface_cohomology(const Mesh& m, const Topology&)
{
    MESH_BEM_CHECK(m.dim == 3, "surface cohomology needs a 3D surface mesh");
    const auto m64 = to_mesh64(m);
    return proc::surface_cohomology(proc::build_surface_topology(m64));
}

LoopClassification classify_loops(const Mesh& m, const Topology&, const SurfaceCohomology& c)
{
    MESH_BEM_CHECK(m.dim == 3, "loop classification needs a 3D surface mesh");
    const auto m64 = to_mesh64(m);
    return proc::classify_loops(m64, proc::build_surface_topology(m64), c);
}

double linking_number(const std::vector<Vec3>& a, const std::vector<Vec3>& b)
{
    return proc::linking_number(to_eigen(a), to_eigen(b));
}

std::vector<std::vector<Vec3>> pushed_loops(const Mesh& m, const std::vector<EdgeLoop>& loops, double offset)
{
    const auto m64 = to_mesh64(m);
    const auto t = proc::build_surface_topology(m64);
    std::vector<std::vector<Vec3>> out;
    for (const auto& l : loops)
    {
        std::vector<Vec3> poly;
        for (const auto& p : proc::pushed_loop(m64, t, l, offset))
        {
            poly.push_back(vec3(p.x(), p.y(), p.z()));
        }
        out.push_back(std::move(poly));
    }
    return out;
}

std::vector<Vec3> pushed_loop(const Mesh& m, const Topology&, const EdgeLoop& l, double offset)
{
    const auto m64 = to_mesh64(m);
    std::vector<Vec3> out;
    for (const auto& p : proc::pushed_loop(m64, proc::build_surface_topology(m64), l, offset))
    {
        out.push_back(vec3(p.x(), p.y(), p.z()));
    }
    return out;
}

} // namespace mesh_tools::bem

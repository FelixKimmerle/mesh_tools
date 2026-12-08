#include "prepared_mesh.hpp"

namespace mesh_tools::viewer
{

namespace
{
// Maps the progress of a sub-step onto [lo, hi] of the whole job.
proc::ProgressFn sub_progress(JobProgress* progress, float lo, float hi)
{
    if (!progress)
    {
        return {};
    }
    return [=](std::string_view stage, float f) { progress->set(stage, lo + (hi - lo) * f); };
}
} // namespace

MeshGeometry build_geometry_with_bvh(const proc::Mesh64& mesh, proc::TopologyMode mode, const Eigen::Vector3d& origin,
                                     JobProgress* progress, float lo, float hi)
{
    const float split = lo + 0.8f * (hi - lo);
    MeshGeometry g = build_mesh_geometry(mesh, mode, origin, sub_progress(progress, lo, split));
    if (progress)
    {
        progress->set("Building ray tracing BVH", split);
    }
    g.bvh = build_surface_bvh(g);
    return g;
}

PreparedMesh prepare_mesh(std::string name, std::filesystem::path source, proc::Mesh64 mesh, JobProgress* progress)
{
    PreparedMesh r;
    r.name = std::move(name);
    r.source = std::move(source);
    if (progress)
    {
        progress->set("Data ranges", 0.30f);
    }
    r.info = describe_mesh(mesh);
    r.origin = r.info.bounds.valid() ? r.info.bounds.center() : Eigen::Vector3d::Zero();
    r.boundary = build_geometry_with_bvh(mesh, proc::TopologyMode::Boundary, r.origin, progress, 0.35f, 1.0f);
    r.mesh = std::make_shared<const proc::Mesh64>(std::move(mesh));
    return r;
}

PreparedMesh prepare_same_topology(std::string name, proc::Mesh64 mesh, const Eigen::Vector3d& origin,
                                   const MeshGeometry& boundary, std::shared_ptr<const PerCellGeometry> cells)
{
    PreparedMesh r;
    r.name = std::move(name);
    r.info = describe_mesh(mesh);
    r.origin = origin;
    r.boundary = boundary; // copy (the BVH inside is shared)
    r.cells = std::move(cells);
    r.mesh = std::make_shared<const proc::Mesh64>(std::move(mesh));
    return r;
}

} // namespace mesh_tools::viewer

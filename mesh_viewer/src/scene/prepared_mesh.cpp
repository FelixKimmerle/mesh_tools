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
    r.boundary = build_mesh_geometry(mesh, proc::TopologyMode::Boundary, r.origin, sub_progress(progress, 0.35f, 1.0f));
    r.boundary.enable_bvh(); // pickable: built on first use, or in the background by an interactive scene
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

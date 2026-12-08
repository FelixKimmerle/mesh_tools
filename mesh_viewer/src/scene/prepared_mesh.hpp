#pragma once

#include "core/mesh_types.hpp"
#include "job_progress.hpp"
#include "mesh_info.hpp"
#include "render/mesh_geometry.hpp"
#include "render/per_cell_geometry.hpp"
#include "time_series.hpp"

#include <Eigen/Dense>

#include <filesystem>
#include <memory>
#include <optional>
#include <string>

namespace mesh_tools::viewer
{

// A mesh with everything the scene needs to show it, prepared on a worker
// thread (imports and mesh outputs of filters).
struct PreparedMesh
{
    std::string name;
    std::filesystem::path source; // empty for generated / derived meshes
    std::shared_ptr<const proc::Mesh64> mesh;
    MeshInfo info;
    Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    MeshGeometry boundary;
    // Per-cell geometry that can be reused as is (derived meshes with the same
    // topology); otherwise it is built in the background after adding.
    std::shared_ptr<const PerCellGeometry> cells;
    // Non-null when loaded from a multi-step time-series file (e.g. Exodus II / PVD).
    std::shared_ptr<io::TimeSeriesReader> time_series;
    std::optional<TimeStep> initial_step;
};

// Summary, outer surface and BVH of a new mesh.
PreparedMesh prepare_mesh(std::string name, std::filesystem::path source, proc::Mesh64 mesh,
                          JobProgress* progress = nullptr);

// For a mesh that only differs from `like` in its data arrays (same points and
// cells, e.g. a filter added a field): reuses the geometry of `like`, so only
// the summary (data ranges) is computed.
PreparedMesh prepare_same_topology(std::string name, proc::Mesh64 mesh, const Eigen::Vector3d& origin,
                                   const MeshGeometry& boundary, std::shared_ptr<const PerCellGeometry> cells);

// Render geometry plus its ray tracing BVH (prebuilt so the first pick is instant),
// reporting progress in [lo, hi].
MeshGeometry build_geometry_with_bvh(const proc::Mesh64& mesh, proc::TopologyMode mode, const Eigen::Vector3d& origin,
                                     JobProgress* progress, float lo, float hi);

} // namespace mesh_tools::viewer

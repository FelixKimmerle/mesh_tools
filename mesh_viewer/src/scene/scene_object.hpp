#pragma once

#include "coloring.hpp"
#include "core/topology/mesh_topology.hpp"
#include "job_progress.hpp"
#include "mesh_info.hpp"
#include "render/gpu_mesh.hpp"
#include "render/mesh_geometry.hpp"
#include "selection.hpp"

#include <Eigen/Dense>

#include <cstdint>
#include <filesystem>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

struct RenderSettings;

// CPU and GPU copy of one renderable geometry. The CPU copy is kept for
// picking (ray tracing) and for looking up cells / faces.
struct GeometrySet
{
    std::shared_ptr<const MeshGeometry> cpu;
    std::unique_ptr<GpuMesh> gpu;
    std::optional<ColorBy> scalars_for; // what the GPU scalars currently hold
    // Topology face id of every render face (proc::topology_faces), built in the
    // background once the object's topology exists (id labels).
    std::shared_ptr<const std::vector<uint32_t>> face_ids;
    std::future<std::vector<uint32_t>> pending_face_ids;

    explicit operator bool() const
    {
        return cpu && gpu;
    }
};

// One mesh in the scene: the source mesh (kept for topology-dependent
// features), its summary and its GPU representations.
struct SceneObject
{
    ObjectId id = 0; // unique within the scene, stable while the object exists
    std::string name;
    std::filesystem::path source; // empty for generated meshes
    ObjectId producer = 0;        // filter that made it (0: loaded / generated)
    uint64_t version = 1;         // bumped when the data is replaced (downstream filters re-run)
    std::shared_ptr<const proc::Mesh64> mesh;
    MeshInfo info;
    bool visible = true;
    std::vector<uint8_t> block_visible; // one flag per cell block
    ColorBy color;                      // solid by default; see set_color_by()

    // Geometry is stored relative to `origin`; `model` places it in the world.
    Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();

    // Outer surface, always present.
    GeometrySet boundary;
    // Every cell separately (exploded view). Prefetched in the background right
    // after the import (with its BVH), so it is usually ready on first use.
    GeometrySet cells;
    std::shared_ptr<const MeshGeometry> reusable_cells; // shared with the input (derived meshes), uploaded on demand
    std::future<MeshGeometry> pending_cells;
    std::shared_ptr<JobProgress> cells_progress;

    // Unique ids of nodes / edges / faces / elements (proc::MeshTopology). Built on
    // demand in the background (when id labels are switched on).
    std::shared_ptr<const proc::MeshTopology> topology;
    std::future<proc::MeshTopology> pending_topology;
    std::shared_ptr<JobProgress> topology_progress;

    // Highlight geometry of selected cells (all their faces) and selected blocks
    // (their own outer surface), so the outline shows them completely ("x-ray")
    // although the displayed surface only has the outer faces of the mesh.
    struct SelectionGeometry
    {
        std::vector<SelectionItem> key; // the items it was built for
        GeometrySet geometry;
    };
    SelectionGeometry selected_cells;
    SelectionGeometry selected_blocks;

    // The geometry currently drawn (per-cell geometry once ready in the exploded view).
    const GeometrySet& displayed(const RenderSettings& settings) const;

    // Colors by a field (or solid with nullopt association) and rescales the
    // range to the data. GPU scalars are updated by Scene::update().
    void set_color_by(std::optional<FieldAssociation> association, const std::string& field, int component);
    // Solid color (false) or one color per cell block (true), no field.
    void set_solid_coloring(bool block_colors);

    // World-space bounding sphere.
    Eigen::Vector3f world_center() const;
    float world_radius() const;
};

} // namespace mesh_tools::viewer

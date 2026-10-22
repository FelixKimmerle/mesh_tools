#pragma once

#include "coloring.hpp"
#include "job_progress.hpp"
#include "mesh_loader.hpp"
#include "render/gpu_mesh.hpp"
#include "render/mesh_geometry.hpp"
#include "render/viewport_renderer.hpp"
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

class VulkanContext;
struct RenderSettings;

// CPU and GPU copy of one renderable geometry. The CPU copy is kept for
// picking (ray tracing) and for looking up cells / faces.
struct GeometrySet
{
    std::shared_ptr<const MeshGeometry> cpu;
    std::unique_ptr<GpuMesh> gpu;
    std::optional<ColorBy> scalars_for; // what the GPU scalars currently hold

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
    std::future<MeshGeometry> pending_cells;
    std::shared_ptr<JobProgress> cells_progress;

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

// The set of loaded meshes plus the background jobs that load / prepare them.
//
// Heavy work (file reading, topology extraction, triangulation) runs on worker
// threads; update() picks up finished jobs and uploads them on the main thread.
class Scene
{
  public:
    explicit Scene(const VulkanContext& ctx);
    ~Scene();

    // Starts loading a mesh file in the background.
    void import_file(const std::filesystem::path& path);

    // Adds an in-memory mesh synchronously (e.g. generated geometry).
    SceneObject& add_mesh(std::string name, proc::Mesh64 mesh, const Eigen::Vector3d& offset = Eigen::Vector3d::Zero());

    // Finishes background jobs; starts per-cell geometry jobs if `settings` needs them.
    // Returns the ids of objects added this call (e.g. to select / frame them).
    std::vector<ObjectId> update(const RenderSettings& settings);

    void remove(ObjectId id);
    void clear();

    SceneObject* find(ObjectId id);
    const SceneObject* find(ObjectId id) const;

    std::vector<DrawItem> draw_items(const RenderSettings& settings) const;
    // Triangles to highlight for the current selection (builds / caches the
    // highlight geometry of selected cells and blocks).
    std::vector<HighlightItem> highlight_items(const Selection& selection, const RenderSettings& settings);

    // World-space bounding sphere of all visible objects (nullopt if empty).
    std::optional<std::pair<Eigen::Vector3f, float>> bounds() const;

    const std::vector<std::unique_ptr<SceneObject>>& objects() const
    {
        return m_objects;
    }
    size_t pending_imports() const
    {
        return m_imports.size();
    }
    bool busy() const;
    // Running background jobs (imports, exploded geometry) for progress display.
    std::vector<JobProgress::Snapshot> jobs() const;

  private:
    struct ImportResult
    {
        std::string name;
        std::filesystem::path source;
        std::shared_ptr<const proc::Mesh64> mesh;
        MeshInfo info;
        Eigen::Vector3d origin;
        MeshGeometry boundary;
    };

    static ImportResult prepare(std::string name, std::filesystem::path source, proc::Mesh64 mesh,
                                JobProgress* progress = nullptr);
    SceneObject& add_prepared(ImportResult&& result);
    void start_cell_geometry(SceneObject& obj);

    struct ImportJob
    {
        std::future<ImportResult> result;
        std::shared_ptr<JobProgress> progress;
    };

    const VulkanContext& m_ctx;
    std::vector<std::unique_ptr<SceneObject>> m_objects;
    std::vector<ImportJob> m_imports;
    ObjectId m_next_id = 1;
};

} // namespace mesh_tools::viewer

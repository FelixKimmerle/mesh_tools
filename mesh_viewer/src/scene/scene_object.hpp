#pragma once

#include "coloring.hpp"
#include "core/topology/mesh_topology.hpp"
#include "job_progress.hpp"
#include "mesh_info.hpp"
#include "render/gpu_cells.hpp"
#include "render/gpu_mesh.hpp"
#include "render/mesh_geometry.hpp"
#include "render/per_cell_geometry.hpp"
#include "selection.hpp"
#include "time_series.hpp"

#include <Eigen/Dense>

#include <cstdint>
#include <filesystem>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace mesh_tools::viewer
{

struct RenderSettings;

// Playback state of one time axis: the steps of one object (SceneObject::TimeSeriesState) or the
// scene's shared timeline (Timeline). The viewport's transport bar works on either.
struct Transport
{
    std::vector<double> times;
    size_t current_step = 0;
    bool playing = false;
    bool loop = true;
    float fps = 8.0f;
    double accumulator = 0.0;

    size_t num_steps() const
    {
        return times.size();
    }
    double current_time() const
    {
        return current_step < times.size() ? times[current_step] : 0.0;
    }
    // The last step at or before time `t` (the first one before the start).
    size_t step_at(double t) const;

    void toggle_play()
    {
        playing = !playing;
        accumulator = 0.0;
    }
    size_t prev_step() const
    {
        const size_t n = num_steps();
        return n == 0 ? 0 : (current_step > 0 ? current_step - 1 : (loop ? n - 1 : 0));
    }
    size_t next_step() const
    {
        const size_t n = num_steps();
        return n == 0 ? 0 : (current_step + 1 < n ? current_step + 1 : (loop ? 0 : n - 1));
    }
};

// One timeline for all time-series objects (the default): they play together, each showing its
// last step at or before the timeline's position, on one of three axes (TimelineAxis). With `sync`
// off every object has its own player.
enum class TimelineAxis
{
    // Time series of real times that cover the same range (or just one): their times, the union
    // of their steps. Harmonic animations follow at the phase t * f (without a frequency: at the
    // timeline's progress).
    Time,
    // Only harmonic animations: the phase in periods (0 <= t < 1), the union of their steps. All
    // show the same point of the period, whatever their frequencies and step counts.
    Phase,
    // Time series of different time ranges (other simulations, other units): each runs from its
    // first to its last step over 0..1, so all start and end together; harmonic animations run one
    // period over it.
    Progress,
};

struct Timeline : Transport
{
    bool sync = true;
    TimelineAxis axis = TimelineAxis::Time;
};

// CPU and GPU copy of one explicit geometry. The CPU copy is kept for
// picking (ray tracing) and for looking up cells / faces.
struct GeometrySet
{
    struct CachedScalars
    {
        ColorBy key;
        Buffer display; // of the surface as it is drawn
        Buffer corners; // of every corner of every face: only while there is a gap between the cells
    };

    std::shared_ptr<const MeshGeometry> cpu;
    std::unique_ptr<GpuMesh> gpu;
    // GPU scalar buffers cached for active view colorings (usually 1; >1 when viewports color
    // this object by different fields in the same frame).
    std::vector<CachedScalars> scalar_cache;
    // Topology face id of every render face (MeshGeometry::compute_face_ids), built in the
    // background once the object's topology exists (id labels).
    std::shared_ptr<const std::vector<uint32_t>> face_ids;
    std::future<std::vector<uint32_t>> pending_face_ids;

    const CachedScalars* find_scalars(const ColorBy& color) const
    {
        for (const auto& entry : scalar_cache)
        {
            if (entry.key.same_values(color))
            {
                return &entry;
            }
        }
        return nullptr;
    }

    explicit operator bool() const
    {
        return cpu && gpu;
    }
};

// The exploded view: every cell separately, drawn by vertex pulling.
struct CellSet
{
    struct CachedScalars
    {
        ColorBy key;
        GpuCells::ScalarSet set;
    };

    std::shared_ptr<const PerCellGeometry> cpu;
    std::unique_ptr<GpuCells> gpu;
    // Declared after `gpu` so ScalarSets are destroyed before GpuCells' descriptor layout.
    std::vector<CachedScalars> scalar_cache;

    VkDescriptorSet find_scalars(const ColorBy& color) const
    {
        for (const auto& entry : scalar_cache)
        {
            if (entry.key.same_values(color))
            {
                return entry.set.set;
            }
        }
        return VK_NULL_HANDLE;
    }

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
    // Every cell separately (exploded view). Built in the background right after
    // the import (cheap: the mesh in float / uint32 plus a BVH over cells), so it
    // is ready when the exploded view is switched on.
    CellSet cells;
    std::shared_ptr<const PerCellGeometry> reusable_cells; // shared with the input (derived meshes), uploaded on demand
    std::future<std::shared_ptr<const PerCellGeometry>> pending_cells;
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

    // Optional time-series state when loaded from a multi-step dataset (Exodus II / PVD).
    // Geometry / topology / BVH / GPU mesh stay fixed; switching steps replaces only field data.
    struct TimeSeriesState : Transport
    {
        std::shared_ptr<io::TimeSeriesReader> reader;
        bool lock_color_range = false;
        bool harmonic = false;  // steps computed from complex fields (HarmonicSeriesReader); times: phases
        double frequency = 0.0; // harmonic: the fields' frequency (0: none given)
        std::unordered_map<size_t, TimeStep> cache;
        std::unordered_map<size_t, FieldsInfo> cached_info; // of steps shown before
        // While it plays, the next step (next_index) is read ahead in the background.
        std::future<std::pair<TimeStep, FieldsInfo>> next;
        size_t next_index = 0;
        // SceneObject::mesh as made for the steps: written again if nobody else (a filter's job) reads it.
        std::shared_ptr<proc::Mesh64> own_mesh;
        // Cached global [min, max] across all steps, keyed by ColorBy::same_values().
        std::vector<std::pair<ColorBy, ValueRange>> range_cache;

        // Playback log summary: steps shown during playback are logged at debug level and
        // summarized at info level every few seconds and when playback stops.
        struct PlaybackStats
        {
            size_t steps = 0;
            size_t loads = 0; // steps read from disk (not cached)
            double ms = 0.0;
            double seconds = 0.0;
        } playback_stats;

        // The step to show at time `t` of the shared timeline: the last one at or before `t`
        // (the first before the start). Harmonic animations: `t` is a phase in periods (wraps).
        size_t step_at(double t) const;
    };
    std::optional<TimeSeriesState> time_series;

    // Requested by the UI, done by Scene::update(): play the complex fields as a time series of
    // this many steps per period (Scene::animate_harmonic), or 0 to stop (stop_harmonic).
    std::optional<int> harmonic_request;

    bool has_time_series() const
    {
        return time_series && time_series->num_steps() > 1;
    }

    // True if the per-cell geometry is drawn (exploded view, once it is ready);
    // otherwise the boundary is (shrunk towards the cell centers when exploded).
    bool shows_cells(const RenderSettings& settings) const;

    // Data range for `c`: when `full_series` is true and this object has a time series
    // (or harmonic animation), returns the global min/max across all steps (or over the
    // full harmonic cycle). Otherwise returns the range on the current step's mesh.
    ValueRange color_range(const ColorBy& c, bool full_series = false);

    // Colors by a field (or solid with nullopt association) and rescales the
    // range to the data (or full series when Lock range is active).
    void set_color_by(std::optional<FieldAssociation> association, const std::string& field, int component);
    // The complex part shown (complex arrays). Phase: the range [-pi, pi] and, if the default color
    // map is on, the cyclic one (back to the default when leaving phase).
    void set_complex_part(ComplexPart part);
    // Solid color (false) or one color per cell block (true), no field.
    void set_solid_coloring(bool block_colors);

    // World-space bounding sphere.
    Eigen::Vector3f world_center() const;
    float world_radius() const;
};

} // namespace mesh_tools::viewer

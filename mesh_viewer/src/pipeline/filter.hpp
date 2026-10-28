#pragma once

#include "core/filters/glyphs.hpp"
#include "core/mesh_types.hpp"
#include "render/mesh_geometry.hpp"
#include "scene/job_progress.hpp"
#include "scene/mesh_info.hpp"
#include "scene/prepared_mesh.hpp"
#include "scene/selection.hpp"

#include <Eigen/Dense>

#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

// The processing pipeline: data objects and the filters connecting them.
//
// The graph is bipartite and explicit, unlike ParaView where a filter and its
// output are one item:
//
//     heart.vtu ──► [Gradient 1] ──► Gradient 1/mesh ──► [Glyphs 1] ──► Glyphs 1/glyphs
//     (data)          (filter)          (data)              (filter)        (data)
//
// * Data objects are what can be shown, selected and fed into filters: meshes
//   (SceneObject) and glyph sets (GlyphObject). They know the filter that
//   produced them (`producer`, 0 for loaded files).
// * A filter has typed input ports, each connected to one data object, and
//   typed output ports, each owning one data object. Inputs can be re-connected
//   to any data object of the right kind (Properties panel).
// * Filters run on worker threads. A filter re-runs when one of its parameters
//   changes or one of its inputs was replaced (data objects carry a version), so
//   changes propagate downstream automatically.
//
// Adding a filter: implement the algorithm in mesh_proc (core/filters/), wrap it
// in a Filter in its own file (<name>_filter.cpp: ports, parameters + UI,
// check(), make_job()), declare its factory in filters.hpp and list it in
// filter_types() (filter_registry.cpp). Parameters are plain members, so a
// scripting layer can later set them by name.
namespace mesh_tools::viewer
{

enum class DataKind
{
    Mesh,
    Glyphs,
};
const char* to_string(DataKind kind);

struct Port
{
    std::string name; // "input", "mesh", "glyphs", ...
    DataKind kind = DataKind::Mesh;
};

// One input data object as a filter sees it. The shared data is immutable, so
// a job may keep and use it on its worker thread; `info` is for the parameter
// UI on the main thread only.
struct InputData
{
    ObjectId id = 0;
    std::string name;
    DataKind kind = DataKind::Mesh;

    // Mesh
    std::shared_ptr<const proc::Mesh64> mesh;
    const MeshInfo* info = nullptr;               // main thread only
    std::shared_ptr<const MeshGeometry> boundary; // outer surface (surface nodes, mean edge length)
    std::shared_ptr<const MeshGeometry> cells;    // per-cell geometry if ready (nullptr otherwise)

    // Glyphs
    std::shared_ptr<const proc::GlyphSet> glyphs;

    // Placement shared by both: geometry is relative to `origin`, `model` places it.
    Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
};

// The result of a job for one output port (same order as output_ports()).
struct OutputData
{
    DataKind kind = DataKind::Mesh;
    std::optional<PreparedMesh> mesh;             // Mesh
    std::shared_ptr<const proc::GlyphSet> glyphs; // Glyphs
    Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
    // On the first run, hide the input this output replaces visually (e.g. the
    // same mesh with an additional field would z-fight with its input).
    bool hides_input = false;
};

class Filter
{
  public:
    // Runs on a worker thread; reports progress, throws on errors.
    using Job = std::function<std::vector<OutputData>(JobProgress& progress)>;

    virtual ~Filter() = default;

    virtual const char* type_name() const = 0;
    virtual std::vector<Port> input_ports() const = 0;
    virtual std::vector<Port> output_ports() const = 0;

    // Called once when the filter is created or an input is re-connected:
    // pick sensible defaults (e.g. the first suitable array).
    virtual void init_parameters(std::span<const InputData> inputs) = 0;
    // Parameter UI. Returns true when a parameter changed (the filter re-runs).
    virtual bool draw_parameters(std::span<const InputData> inputs) = 0;
    // Why the filter cannot run with the current inputs / parameters (empty: it can).
    virtual std::string check(std::span<const InputData> inputs) const = 0;
    // Snapshot of the parameters + inputs as a job (main thread; the job runs on a worker).
    virtual Job make_job(std::span<const InputData> inputs) const = 0;
};

// A filter in the scene: its connections, outputs and run state.
struct FilterNode
{
    ObjectId id = 0;
    std::string name; // "Gradient 1"
    std::unique_ptr<Filter> filter;
    std::vector<ObjectId> inputs;  // per input port: the connected data object (0: none)
    std::vector<ObjectId> outputs; // per output port: the produced data object (0: not yet run)

    // Re-run bookkeeping: parameters / input versions of the last started run.
    uint64_t params_version = 1;
    uint64_t ran_params_version = 0;
    std::vector<uint64_t> ran_input_versions;

    std::future<std::vector<OutputData>> job;
    std::shared_ptr<JobProgress> progress;
    std::string error; // of the last run, or why it cannot run
    double last_run_ms = 0.0;

    bool running() const
    {
        return job.valid();
    }
};

// Registry of the filter types (menus, later scripting: create by name).
struct FilterType
{
    const char* name;
    const char* description;
    std::vector<DataKind> inputs; // kinds of the input ports (for enabling menu entries)
    std::function<std::unique_ptr<Filter>()> create;
};
const std::vector<FilterType>& filter_types();
const FilterType* find_filter_type(std::string_view name);

} // namespace mesh_tools::viewer

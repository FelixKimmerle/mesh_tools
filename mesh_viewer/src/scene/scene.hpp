#pragma once

#include "glyph_object.hpp"
#include "mark_set.hpp"
#include "job_progress.hpp"
#include "labels/id_labels.hpp"
#include "pipeline/filter.hpp"
#include "prepared_mesh.hpp"
#include "render/gpu_mesh.hpp"
#include "render/mesh_geometry.hpp"
#include "render/view.hpp"
#include "render/viewport_renderer.hpp"
#include "scene_object.hpp"
#include "selection.hpp"

#include <Eigen/Dense>

#include <cstdint>
#include <filesystem>
#include <future>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace mesh_tools::viewer
{

class VulkanContext;
struct RenderSettings;

// Everything ViewportRenderer::record() draws for one View in a frame.
struct ViewDrawLists
{
    std::vector<DrawItem> items;
    std::vector<GlyphDrawItem> glyphs;
    std::vector<HighlightItem> highlight;
    std::vector<MarkItem> marks;
};

// The set of loaded meshes plus the background jobs that load / prepare them,
// and the processing pipeline (filters and their outputs, see pipeline/filter.hpp).
//
// Heavy work (file reading, topology extraction, triangulation) runs on worker
// threads; update() picks up finished jobs and uploads them on the main thread.
class Scene
{
  public:
    explicit Scene(const VulkanContext& ctx);
    ~Scene();

    // Interactive (the default: the app, Python's Figure.show()): everything picking and the
    // exploded view need is built up front, in the background jobs that prepare a mesh, so a
    // mesh is shown with its ray tracing BVH ready and the exploded view geometry is
    // prefetched. Render-only (batch screenshots, Python images): neither is built ahead; the
    // exploded geometry only when the exploded view is shown, a BVH only if id labels ask for
    // ray hits (then on first use). Switching to interactive builds what is missing now.
    void set_interactive(bool interactive);
    bool interactive() const
    {
        return m_interactive;
    }

    // Starts loading a mesh file in the background. `replace`: it takes the place of everything else, but only once
    // it has been read; files that are still being read are given up.
    void import_file(const std::filesystem::path& path, bool replace = false);
    // Why the file that was imported last could not be read (empty: it could, or is not finished).
    const std::string& import_problem() const
    {
        return m_import_problem;
    }
    // Loads a mesh or time series file now (scripts, Python). Throws if it cannot be read.
    SceneObject& load_file(const std::filesystem::path& path);

    // Adds an in-memory mesh synchronously (e.g. generated geometry).
    SceneObject& add_mesh(std::string name, proc::Mesh64 mesh, const Eigen::Vector3d& offset = Eigen::Vector3d::Zero());

    // Finishes background jobs; starts per-cell geometry jobs if `settings` needs them.
    // Returns the ids of objects added this call (e.g. to select / frame them).
    std::vector<ObjectId> update(const RenderSettings& settings);

    // Syncs per-view coloring overrides (ranges after time steps / harmonic changes / filter
    // re-runs) and ensures every active view's GPU scalar buffers are uploaded (evicting unused
    // ones). Call before draw_items() when rendering one or more views.
    void sync_views(std::span<View* const> views);

    // Switches a time-series object to 0-based `step`, replacing only its field data
    // without rebuilding geometry/topology/BVH. Downstream filters re-run automatically.
    // With the shared timeline on, every time-series object moves to that step's time.
    bool set_time_step(ObjectId id, size_t step);
    // Toggles Lock range on a time-series / harmonic object: when enabled, rescales active
    // color ranges (object + per-view overrides) to the global min/max across all steps or
    // over the full harmonic cycle; when disabled, rescales back to the current step.
    void set_lock_color_range(ObjectId id, bool locked, std::span<View* const> views = {});
    // The shared timeline (Timeline::sync) and moving it to one of its steps.
    Timeline& timeline()
    {
        return m_timeline;
    }
    const Timeline& timeline() const
    {
        return m_timeline;
    }
    bool set_timeline_step(size_t step);
    // Where on its own axis `obj` (a time series) is at the shared timeline's current step: the
    // timeline's time, or for a harmonic animation among real times its phase there.
    double timeline_time_for(const SceneObject& obj) const;
    // Rebuilds the shared timeline's times when time-series objects came or went (done by
    // update_time_series() every frame; call it before reading timeline() outside a frame).
    void sync_timeline();
    // True if the object's time series plays (by itself or with the shared timeline).
    bool playing(const SceneObject& obj) const;
    // Plays the complex (time-harmonic) fields of an object as a looping time series of
    // `steps_per_period` steps (u(t) = Re(u_hat exp(i omega t)), mesh_proc::harmonic_time_step),
    // with the color range fixed over the whole period. False if the object has no complex
    // fields or already is a time series.
    bool animate_harmonic(ObjectId id, int steps_per_period);
    // Back to the complex fields.
    void stop_harmonic(ObjectId id);
    // Advances playing time-series objects by `dt` seconds. Returns true if any object is playing.
    bool update_time_series(float dt);
    // True while any time series plays (per-step messages then go to the debug log).
    bool time_series_playing() const;
    // First scene object that has a multi-step time series (nullptr if none).
    SceneObject* first_time_series_object();
    const SceneObject* first_time_series_object() const;

    // Removes a mesh, glyph set or filter together with everything depending on it
    // (filters using it as input, their outputs, ...).
    void remove(ObjectId id);
    void clear();
    // `id` plus everything that depends on it (what remove(id) removes).
    std::vector<ObjectId> dependents(ObjectId id) const;

    SceneObject* find(ObjectId id);
    const SceneObject* find(ObjectId id) const;
    GlyphObject* find_glyphs(ObjectId id);
    const GlyphObject* find_glyphs(ObjectId id) const;
    // Marks nodes, edges (node pairs) or cells of mesh `object` (see MarkSet; only the ids of
    // `set.kind` are used). Throws std::out_of_range for ids the mesh does not have.
    MarkSet& add_marks(ObjectId object, MarkSet set);
    MarkSet* find_marks(ObjectId id);
    const MarkSet* find_marks(ObjectId id) const;
    const std::vector<std::unique_ptr<MarkSet>>& mark_sets() const
    {
        return m_marks;
    }
    // Marked nodes / edges shown in `view` (marked cells come with highlight_items()).
    std::vector<MarkItem> mark_items(const View& view) const;
    FilterNode* find_filter(ObjectId id);
    const FilterNode* find_filter(ObjectId id) const;
    bool contains(ObjectId id) const;
    // Name of a mesh, glyph set or filter ("?" if unknown).
    std::string name_of(ObjectId id) const;

    // --- Pipeline ---
    // Adds a filter of a registered type (filter_types()) with `input` on its first port.
    // It runs in the background from the next update(). Returns its id (0 if the type is unknown).
    ObjectId add_filter(std::string_view type, ObjectId input);
    // Connects input `port` of a filter to a data object (no cycles: not to its own downstream).
    bool connect(ObjectId filter, size_t port, ObjectId data);
    // Renames a filter and its outputs ("<filter>/<port>").
    void rename_filter(ObjectId filter, std::string name);
    // Marks a filter's parameters as changed: it re-runs.
    void touch(ObjectId filter);
    // A data object as filter input (nullopt if it does not exist).
    std::optional<InputData> input_data(ObjectId id) const;
    // All data objects of a kind (ids), for input selection.
    std::vector<ObjectId> data_objects(DataKind kind) const;
    std::vector<InputData> filter_inputs(const FilterNode& node) const;

    // The mesh of this view that "Color by" is about: the selected one, or the only one it shows. Null: not clear.
    SceneObject* colored_object(const View& view, const Selection& selection);
    // The time series of this view that its time bar moves: the colored mesh, or the first one it shows.
    SceneObject* time_object(const View& view, const Selection& selection);

    std::vector<GlyphDrawItem> glyph_draw_items(const View& view) const;

    std::vector<DrawItem> draw_items(const View& view) const;
    // What the id labels need per drawn object (topology and face ids, once built).
    std::vector<LabelSource> label_sources(const View& view) const;
    // Triangles to highlight for the current selection (builds / caches the
    // highlight geometry of selected cells and blocks).
    std::vector<HighlightItem> highlight_items(const Selection& selection, const View& view);
    // All draw lists needed to render `view` in one call.
    ViewDrawLists draw_lists(const View& view, const Selection& selection)
    {
        return {draw_items(view), glyph_draw_items(view), highlight_items(selection, view), mark_items(view)};
    }

    // World-space bounding sphere of the visible objects (in `view`, or anywhere without one;
    // nullopt if empty).
    std::optional<std::pair<Eigen::Vector3f, float>> bounds(const View* view = nullptr) const;
    // The sphere around spheres, as bounds() has it (nullopt if there are none).
    static std::optional<std::pair<Eigen::Vector3f, float>> around(
        std::span<const std::pair<Eigen::Vector3f, float>> spheres);
    // Bounding sphere of `view`'s visible objects, falling back to the whole scene when none are visible.
    std::optional<std::pair<Eigen::Vector3f, float>> bounds_or_all(const View* view) const
    {
        if (auto b = bounds(view))
        {
            return b;
        }
        return view ? bounds() : std::nullopt;
    }
    // World-space bounding sphere of the selected meshes, cell blocks and cells, hidden ones
    // included (nullopt if nothing selected has a size, e.g. only filters).
    std::optional<std::pair<Eigen::Vector3f, float>> selection_bounds(const Selection& selection) const;

    const std::vector<std::unique_ptr<SceneObject>>& objects() const
    {
        return m_objects;
    }
    const std::vector<std::unique_ptr<GlyphObject>>& glyph_objects() const
    {
        return m_glyphs;
    }
    const std::vector<std::unique_ptr<FilterNode>>& filters() const
    {
        return m_filters;
    }
    size_t pending_imports() const;
    bool busy() const;
    // Running background jobs (imports, exploded geometry) for progress display; jobs
    // younger than JobProgress::show_after_seconds() are left out.
    std::vector<JobProgress::Snapshot> jobs() const;

  private:
    std::unique_ptr<SceneObject> make_object(PreparedMesh&& prepared);
    SceneObject& add_prepared(PreparedMesh&& prepared, bool prefetch_cells = true);
    void start_cell_geometry(SceneObject& obj);
    bool show_step(SceneObject& obj, size_t step);
    bool downstream_busy(ObjectId id) const;
    void upload_scalars(SceneObject& obj, const ColorBy& color, bool gap, bool cells);
    void replace_scalars(SceneObject& obj);
    void sync_view_colors(std::span<View* const> views);
    void sync_scalar_caches(std::span<View* const> views);
    void update_topology(SceneObject& obj, const RenderSettings& settings);
    void update_filters();
    void apply_outputs(FilterNode& node, std::vector<OutputData> outputs);
    void apply_mesh_output(FilterNode& node, size_t port, OutputData& out);
    void apply_glyph_output(FilterNode& node, size_t port, OutputData& out);
    // GlyphObject::series_range of the glyphs `node` just made (see GlyphStyle::series_scale).
    void update_series_range(const FilterNode& node, GlyphObject& glyphs);
    uint64_t version_of(ObjectId id) const;

    struct ImportJob
    {
        std::filesystem::path path;
        std::future<PreparedMesh> result;
        std::shared_ptr<JobProgress> progress;
        bool replace = false;
        bool given_up = false; // nobody wants the result any more
    };

    const VulkanContext& m_ctx;
    std::vector<std::unique_ptr<SceneObject>> m_objects;
    std::vector<std::unique_ptr<GlyphObject>> m_glyphs;
    std::vector<std::unique_ptr<MarkSet>> m_marks;
    std::vector<std::unique_ptr<FilterNode>> m_filters;
    std::vector<ImportJob> m_imports;
    std::string m_import_problem;
    ObjectId m_next_id = 1;
    bool m_interactive = true;
    Timeline m_timeline;
    std::vector<std::pair<ObjectId, size_t>> m_timeline_key; // (object, steps) it was built for
};

} // namespace mesh_tools::viewer

#include "scene.hpp"

#include "harmonic_series.hpp"

#include "app/viewer_log.hpp"
#include "core/cell_geometry.hpp"
#include "core/subset.hpp"
#include "mesh_loader.hpp"
#include "render/render_settings.hpp"
#include "vulkan/context.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <utility>

namespace mesh_tools::viewer
{

// =============================================================================
// Scene
// =============================================================================

Scene::Scene(const VulkanContext& ctx) : m_ctx(ctx)
{
}

Scene::~Scene()
{
    // Pending futures from std::async block in their destructor until the job ends.
    m_ctx.wait_idle();
}

namespace
{

// Reads a mesh or time series file and prepares it for the GPU (surface; with `bvh` its ray
// tracing BVH too); any thread.
PreparedMesh read_and_prepare(const std::filesystem::path& path, JobProgress* progress, bool bvh)
{
    using clock = std::chrono::steady_clock;
    auto ms = [](clock::time_point a, clock::time_point b) {
        return std::chrono::duration<double, std::milli>(b - a).count();
    };
    const auto t0 = clock::now();
    if (progress)
    {
        progress->set("Reading file", -1.0f); // mesh_io has no progress callback: unknown
    }
    LoadedMesh loaded = load_mesh_or_series(path);
    const auto t1 = clock::now();
    PreparedMesh r = prepare_mesh(path.filename().string(), path, std::move(loaded.mesh), progress);
    r.time_series = std::move(loaded.time_series);
    r.initial_step = std::move(loaded.step0);
    if (bvh)
    {
        if (progress)
        {
            progress->set("Building ray tracing BVH", 0.9f);
        }
        r.boundary.build_bvh();
    }
    const auto t2 = clock::now();
    viewer_log.info("{}: read in {:.0f} ms, surface{} in {:.0f} ms", r.name, ms(t0, t1), bvh ? " + BVH" : "",
                    ms(t1, t2));
    return r;
}

// The message with only the name of the file it is about: there is not much room for it.
std::string without_folder(std::string message, const std::filesystem::path& file)
{
    const std::string all = file.string(), name = file.filename().string();
    const size_t folder = all.size() - std::min(name.size(), all.size());
    if (const size_t at = message.find(all); folder > 0 && at != std::string::npos)
    {
        message.erase(at, folder);
    }
    return message;
}

} // namespace

void Scene::import_file(const std::filesystem::path& path, bool replace)
{
    viewer_log.info("Loading {} ...", path.string());
    auto progress = std::make_shared<JobProgress>("Loading " + path.filename().string());
    auto job = [path, progress, bvh = m_interactive] { return read_and_prepare(path, progress.get(), bvh); };
    for (ImportJob& other : m_imports)
    {
        other.given_up = other.given_up || replace;
    }
    m_imports.push_back({path, std::async(std::launch::async, std::move(job)), progress, replace});
    m_import_problem.clear();
}

size_t Scene::pending_imports() const
{
    return size_t(std::count_if(m_imports.begin(), m_imports.end(), [](const ImportJob& j) { return !j.given_up; }));
}

SceneObject& Scene::load_file(const std::filesystem::path& path)
{
    return add_prepared(read_and_prepare(path, nullptr, m_interactive));
}

SceneObject& Scene::add_mesh(std::string name, proc::Mesh64 mesh, const Eigen::Vector3d& offset)
{
    SceneObject& obj = add_prepared(prepare_mesh(std::move(name), {}, std::move(mesh)));
    const Eigen::Vector3d t = obj.origin + offset;
    obj.model.block<3, 1>(0, 3) = Eigen::Vector3f(float(t.x()), float(t.y()), float(t.z()));
    return obj;
}

std::unique_ptr<SceneObject> Scene::make_object(PreparedMesh&& r)
{
    auto obj = std::make_unique<SceneObject>();
    obj->id = m_next_id++;
    obj->name = std::move(r.name);
    obj->source = std::move(r.source);
    obj->mesh = std::move(r.mesh);
    obj->info = std::move(r.info);
    obj->block_visible.assign(obj->info.blocks.size(), 1);
    obj->origin = r.origin;
    obj->model.block<3, 1>(0, 3) = Eigen::Vector3f(float(r.origin.x()), float(r.origin.y()), float(r.origin.z()));
    auto boundary_cpu = std::make_shared<const MeshGeometry>(std::move(r.boundary));
    obj->boundary.gpu = std::make_unique<GpuMesh>(m_ctx, *boundary_cpu);
    obj->boundary.cpu = std::move(boundary_cpu);
    obj->reusable_cells = std::move(r.cells);
    if (r.time_series && r.time_series->num_steps() > 1)
    {
        SceneObject::TimeSeriesState ts;
        ts.reader = std::move(r.time_series);
        ts.times = ts.reader->times();
        if (r.initial_step)
        {
            ts.cache.emplace(0, std::move(*r.initial_step));
        }
        obj->time_series = std::move(ts);
    }
    return obj;
}

void Scene::set_interactive(bool interactive)
{
    m_interactive = interactive;
    if (!interactive)
    {
        return;
    }
    // What a render-only scene left out: built now (the caller is about to show a window), the
    // exploded view geometry in the background as after an import.
    for (const auto& obj : m_objects)
    {
        obj->boundary.cpu->build_bvh();
        if (obj->cells.cpu)
        {
            obj->cells.cpu->build_bvh();
        }
        else if (obj->reusable_cells)
        {
            obj->reusable_cells->build_bvh();
        }
        else
        {
            start_cell_geometry(*obj); // no-op while one runs: update() adds its BVH then
        }
    }
}

SceneObject& Scene::add_prepared(PreparedMesh&& r, bool prefetch_cells)
{
    if (m_interactive)
    {
        r.boundary.build_bvh(); // normally done by the job that prepared it (then free)
    }
    std::unique_ptr<SceneObject> obj = make_object(std::move(r));

    for (const auto& block : obj->info.blocks)
    {
        if (!block.supported)
        {
            viewer_log.warning("{}: block '{}' ({}) is not supported yet and is not displayed.", obj->name, block.name,
                               block.element_type);
        }
    }

    viewer_log.info("{}: {} points, {} cells in {} block(s); surface: {} triangles, {} edges", obj->name,
                    obj->info.num_points, obj->info.num_cells, obj->info.blocks.size(),
                    obj->boundary.gpu->triangle_count(), obj->boundary.gpu->edge_count());
    if (obj->has_time_series())
    {
        const auto& ts = *obj->time_series;
        viewer_log.info("{}: time series with {} steps (t in [{:.4g}, {:.4g}])", obj->name, ts.num_steps(),
                        ts.times.front(), ts.times.back());
    }

    m_objects.push_back(std::move(obj));
    if (prefetch_cells && m_interactive && !m_objects.back()->reusable_cells)
    {
        start_cell_geometry(*m_objects.back()); // prefetch: likely ready before the exploded view is used
    }
    return *m_objects.back();
}

namespace
{
double ms_since(std::chrono::steady_clock::time_point start)
{
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}
} // namespace

void Scene::start_cell_geometry(SceneObject& obj)
{
    if (obj.cells || obj.pending_cells.valid())
    {
        return;
    }
    if (obj.reusable_cells)
    {
        // Same topology as the input of the filter that made it: upload the input's geometry.
        try
        {
            obj.cells.gpu = std::make_unique<GpuCells>(m_ctx, *obj.reusable_cells);
            obj.cells.cpu = obj.reusable_cells;
        }
        catch (const std::exception& e)
        {
            viewer_log.error("{}: per-cell geometry failed: {}", obj.name, e.what());
        }
        obj.reusable_cells.reset(); // tried once
        return;
    }
    obj.cells_progress = std::make_shared<JobProgress>("Exploded view: " + obj.name);
    obj.pending_cells = std::async(
        std::launch::async, [mesh = obj.mesh, origin = obj.origin, name = obj.name, progress = obj.cells_progress,
                             bvh = m_interactive] {
            const auto start = std::chrono::steady_clock::now();
            auto g = std::make_shared<const PerCellGeometry>(
                *mesh, origin, [&](std::string_view stage, float f) { progress->set(stage, 0.8f * f); });
            if (bvh)
            {
                progress->set("Building ray tracing BVH", 0.8f);
                g->build_bvh();
            }
            viewer_log.info("{}: per-cell geometry{} in {:.0f} ms ({} triangles drawn by vertex pulling)", name,
                            bvh ? " + BVH" : "", ms_since(start), g->triangle_count());
            return std::shared_ptr<const PerCellGeometry>(std::move(g));
        });
}

std::vector<ObjectId> Scene::update(const RenderSettings& settings)
{
    std::vector<ObjectId> added;

    // Finished imports.
    for (auto it = m_imports.begin(); it != m_imports.end();)
    {
        if (!is_ready(it->result))
        {
            ++it;
            continue;
        }
        try
        {
            PreparedMesh mesh = it->result.get();
            if (!it->given_up)
            {
                if (it->replace)
                {
                    clear();
                    added.clear();
                }
                added.push_back(add_prepared(std::move(mesh)).id);
            }
        }
        catch (const std::exception& e)
        {
            viewer_log.error("Import failed: {}", e.what());
            if (!it->given_up)
            {
                m_import_problem = without_folder(e.what(), it->path);
            }
        }
        it = m_imports.erase(it);
    }

    update_filters();

    for (auto& obj : m_objects)
    {
        if (obj->harmonic_request)
        {
            const int steps = *obj->harmonic_request;
            obj->harmonic_request.reset();
            if (steps > 0)
            {
                animate_harmonic(obj->id, steps);
            }
            else
            {
                stop_harmonic(obj->id);
            }
        }
    }

    for (auto& obj : m_objects)
    {
        // Per-cell geometry for the exploded view (normally already prefetched after the import).
        if (settings.explode.active())
        {
            start_cell_geometry(*obj);
        }
        update_topology(*obj, settings);
        if (is_ready(obj->pending_cells))
        {
            try
            {
                std::shared_ptr<const PerCellGeometry> cpu = obj->pending_cells.get();
                if (m_interactive)
                {
                    cpu->build_bvh(); // normally done by the job (then free)
                }
                const auto start = std::chrono::steady_clock::now();
                obj->cells.gpu = std::make_unique<GpuCells>(m_ctx, *cpu);
                viewer_log.info("{}: per-cell geometry uploaded in {:.0f} ms ({:.0f} MB on the GPU)", obj->name,
                                ms_since(start), double(obj->cells.gpu->memory_size()) / 1e6);
                obj->cells.cpu = std::move(cpu);
            }
            catch (const std::exception& e)
            {
                viewer_log.error("{}: per-cell geometry failed: {}", obj->name, e.what());
            }
            obj->cells_progress.reset();
        }
    }
    return added;
}

// Scalars for color mapping, per geometry, cached by (association, field, component, complex_part)
// so multiple viewports can color the same mesh by different fields in the same frame. `gap`: some view
// shows the surface with a gap between the cells, `cells`: the per-cell geometry.
void Scene::upload_scalars(SceneObject& obj, const ColorBy& color, bool gap, bool cells)
{
    if (!color.active())
    {
        return;
    }
    const auto buffer = [this](const std::vector<float>& values) {
        return Buffer::create_for_values(m_ctx, std::span<const float>(values), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);
    };
    if (obj.boundary && !obj.boundary.find_scalars(color))
    {
        if (Buffer display = buffer(display_scalars(*obj.mesh, *obj.boundary.cpu, color)); display.valid())
        {
            obj.boundary.scalar_cache.push_back({color, std::move(display), {}});
        }
    }
    if (gap)
    {
        for (GeometrySet::CachedScalars& entry : obj.boundary.scalar_cache)
        {
            if (entry.key.same_values(color) && !entry.corners.valid())
            {
                entry.corners = buffer(vertex_scalars(*obj.mesh, *obj.boundary.cpu, color));
            }
        }
    }
    if (cells && obj.cells && obj.cells.find_scalars(color) == VK_NULL_HANDLE)
    {
        const auto mode = *color.association == FieldAssociation::Point ? GpuCells::ScalarMode::Point
                                                                        : GpuCells::ScalarMode::Cell;
        GpuCells::ScalarSet set = obj.cells.gpu->create_scalar_set(mode, mesh_scalars(*obj.mesh, color));
        obj.cells.scalar_cache.push_back({color, std::move(set)});
    }
}

// New field values under the same geometry (a time step, harmonic on / off): the cached GPU scalars are
// old. sync_views() uploads the ones that are shown.
void Scene::replace_scalars(SceneObject& obj)
{
    // (frames in flight may still use them)
    if (!obj.boundary.scalar_cache.empty())
    {
        m_ctx.release_later(std::exchange(obj.boundary.scalar_cache, {}));
    }
    if (!obj.cells.scalar_cache.empty())
    {
        m_ctx.release_later(std::exchange(obj.cells.scalar_cache, {}));
    }
}

void Scene::sync_views(std::span<View* const> views)
{
    sync_view_colors(views);
    sync_scalar_caches(views);
}

void Scene::sync_view_colors(std::span<View* const> views)
{
    for (View* view : views)
    {
        for (auto it = view->colors.begin(); it != view->colors.end();)
        {
            SceneObject* obj = find(it->first);
            if (!obj)
            {
                it = view->colors.erase(it);
                continue;
            }
            ColorBy& c = it->second;
            const bool is_harmonic = obj->time_series && obj->time_series->harmonic;
            if (c.active())
            {
                if (is_harmonic && !c.synced_harmonic)
                {
                    auto reader = std::static_pointer_cast<HarmonicSeriesReader>(obj->time_series->reader);
                    if (reader && !find_fields(*reader->source(), *c.association, c.field).empty())
                    {
                        c.range = obj->color_range(c, obj->time_series->lock_color_range);
                        c.complex_part = ComplexPart::Real;
                    }
                    c.synced_harmonic = true;
                    c.synced_version = obj->version;
                }
                else if (!is_harmonic && c.synced_harmonic)
                {
                    if (!find_fields(*obj->mesh, *c.association, c.field).empty())
                    {
                        c.range = data_range(*obj->mesh, c);
                    }
                    c.synced_harmonic = false;
                    c.synced_version = obj->version;
                }
                else if (c.synced_version != obj->version)
                {
                    if (find_fields(*obj->mesh, *c.association, c.field).empty())
                    {
                        apply_solid_coloring(c, false);
                    }
                    else if (!(obj->time_series && obj->time_series->lock_color_range))
                    {
                        c.range = data_range(*obj->mesh, c);
                    }
                    c.synced_version = obj->version;
                }
            }
            else
            {
                c.synced_harmonic = is_harmonic;
                c.synced_version = obj->version;
            }
            ++it;
        }
    }
}

void Scene::sync_scalar_caches(std::span<View* const> views)
{
    for (auto& obj : m_objects)
    {
        std::vector<const ColorBy*> needed;
        auto add_needed = [&](const ColorBy& c) {
            if (!c.active())
            {
                return;
            }
            for (const ColorBy* existing : needed)
            {
                if (existing->same_values(c))
                {
                    return;
                }
            }
            needed.push_back(&c);
        };
        add_needed(obj->color);
        for (const View* view : views)
        {
            add_needed(view->color_of(obj->id, obj->color));
        }

        auto is_needed = [&](const ColorBy& key) {
            return std::any_of(needed.begin(), needed.end(), [&](const ColorBy* c) { return c->same_values(key); });
        };
        const auto drop_others = [&](auto& cache) {
            for (auto it = cache.begin(); it != cache.end();)
            {
                if (is_needed(it->key))
                {
                    ++it;
                    continue;
                }
                m_ctx.release_later(std::move(*it));
                it = cache.erase(it);
            }
        };
        drop_others(obj->boundary.scalar_cache);
        drop_others(obj->cells.scalar_cache);

        const auto any_view = [&](auto&& condition) {
            return std::any_of(views.begin(), views.end(), [&](const View* view) { return condition(view->settings); });
        };
        const bool cells = any_view([&](const RenderSettings& s) { return obj->shows_cells(s); });
        const bool gap = any_view([&](const RenderSettings& s) { return s.exploded() && !obj->shows_cells(s); });
        for (const ColorBy* c : needed)
        {
            upload_scalars(*obj, *c, gap, cells);
        }
    }
}

bool Scene::set_time_step(ObjectId id, size_t step)
{
    SceneObject* obj = find(id);
    if (!obj || !obj->time_series || step >= obj->time_series->num_steps())
    {
        return false;
    }
    if (m_timeline.sync && obj->has_time_series())
    {
        // The whole scene moves to that step's time.
        sync_timeline();
        return set_timeline_step(m_timeline.step_at(obj->time_series->times[step]));
    }
    return show_step(*obj, step);
}

void Scene::set_lock_color_range(ObjectId id, bool locked, std::span<View* const> views)
{
    SceneObject* obj = find(id);
    if (!obj || !obj->time_series)
    {
        return;
    }
    obj->time_series->lock_color_range = locked;
    if (obj->color.active())
    {
        obj->color.range = obj->color_range(obj->color, locked);
    }
    for (View* view : views)
    {
        if (!view)
        {
            continue;
        }
        if (auto it = view->colors.find(obj->id); it != view->colors.end() && it->second.active())
        {
            it->second.range = obj->color_range(it->second, locked);
        }
    }
}

namespace
{
std::pair<TimeStep, FieldsInfo> read_time_step(const io::TimeSeriesReader& reader, size_t step)
{
    TimeStep loaded = reader.read_step(step);
    loaded.merge_complex();
    FieldsInfo fields = describe_fields(loaded);
    return {std::move(loaded), std::move(fields)};
}

// Its next step is still being read (it plays a bit slower then).
bool reading(const SceneObject& obj)
{
    return obj.time_series && obj.time_series->next.valid() && !is_ready(obj.time_series->next);
}
} // namespace

bool Scene::show_step(SceneObject& object, size_t step)
{
    SceneObject* obj = &object;
    if (!obj->time_series || step >= obj->time_series->num_steps())
    {
        return false;
    }
    auto& ts = *obj->time_series;
    if (step == ts.current_step)
    {
        return true;
    }

    const auto start = std::chrono::steady_clock::now();
    const TimeStep* data = nullptr;
    bool from_cache = false;
    if (auto it = ts.cache.find(step); it != ts.cache.end())
    {
        data = &it->second;
        from_cache = true;
    }
    else
    {
        try
        {
            const bool read_ahead = ts.next.valid() && ts.next_index == step;
            auto [loaded, fields] = read_ahead ? ts.next.get() : read_time_step(*ts.reader, step);
            ts.cached_info.insert_or_assign(step, std::move(fields));
            constexpr size_t max_cached_steps = 64;
            if (ts.cache.size() >= max_cached_steps)
            {
                // Evict an arbitrary step that is not the current one.
                for (auto it = ts.cache.begin(); it != ts.cache.end(); ++it)
                {
                    if (it->first != ts.current_step)
                    {
                        ts.cache.erase(it);
                        break;
                    }
                }
            }
            data = &ts.cache.emplace(step, std::move(loaded)).first->second;
        }
        catch (const std::exception& e)
        {
            viewer_log.error("{}: failed to read step {}: {}", obj->name, step, e.what());
            ts.playing = false;
            return false;
        }
    }

    // Background jobs may hold the mesh and must not see it change: then they keep it, and the step goes
    // into a copy of the geometry. (Nobody holds it if there are just these two: only this thread hands
    // it out.) Copying a big mesh for every step would be felt.
    if (!ts.own_mesh || ts.own_mesh != obj->mesh || ts.own_mesh.use_count() > 2)
    {
        ts.own_mesh = std::make_shared<proc::Mesh64>(obj->mesh->without_data());
        obj->mesh = ts.own_mesh;
    }
    std::atomic_thread_fence(std::memory_order_acquire); // (what a job did with it before it let go)
    apply_time_step(*ts.own_mesh, *data);
    if (!ts.cached_info.contains(step))
    {
        ts.cached_info.emplace(step, describe_fields(*data));
    }
    update_mesh_fields_info(obj->info, ts.cached_info.at(step));

    if (obj->color.active() && !ts.lock_color_range)
    {
        if (!find_fields(*obj->mesh, *obj->color.association, obj->color.field).empty())
        {
            obj->color.range = data_range(*obj->mesh, obj->color);
        }
    }
    // Geometry, topology, and BVH are unchanged: replace only the GPU scalars.
    replace_scalars(*obj);

    ts.current_step = step;
    ++obj->version;
    if (playing(*obj))
    {
        const size_t next = ts.next_step();
        if (ts.next.valid() && ts.next_index != next && is_ready(ts.next))
        {
            ts.next = {}; // read for nothing: somebody has jumped to another step
        }
        if (!ts.next.valid() && !ts.cache.contains(next))
        {
            ts.next_index = next;
            ts.next =
                std::async(std::launch::async, [reader = ts.reader, next] { return read_time_step(*reader, next); });
        }
    }
    const double ms = ms_since(start);
    if (playing(*obj))
    {
        auto& stats = ts.playback_stats;
        ++stats.steps;
        stats.loads += from_cache ? 0 : 1;
        stats.ms += ms;
        viewer_log.debug("{}: step {}/{} (t = {:.4g}){} in {:.1f} ms", obj->name, step + 1, ts.num_steps(),
                         ts.current_time(), from_cache ? " [cached]" : "", ms);
    }
    else
    {
        viewer_log.info("{}: step {}/{} (t = {:.4g}){} in {:.1f} ms", obj->name, step + 1, ts.num_steps(),
                        ts.current_time(), from_cache ? " [cached]" : "", ms);
    }
    return true;
}

bool Scene::animate_harmonic(ObjectId id, int steps_per_period)
{
    SceneObject* obj = find(id);
    if (!obj || obj->time_series || !has_complex_fields(*obj->mesh) || steps_per_period < 2)
    {
        return false;
    }
    auto reader = std::make_shared<HarmonicSeriesReader>(obj->mesh, steps_per_period, harmonic_frequency(*obj->mesh));
    SceneObject::TimeSeriesState ts;
    ts.reader = reader;
    ts.times = reader->times();
    ts.current_step = ts.times.size(); // none yet: show_step(0) applies step 0
    ts.playing = !m_timeline.sync;
    ts.loop = true;
    ts.fps = float(steps_per_period) / 2.0f; // one period in 2 s
    ts.lock_color_range = true;
    ts.harmonic = true;
    ts.frequency = harmonic_frequency(*obj->mesh);
    obj->time_series = std::move(ts);
    // a fixed color range over the period: the values a component (or the magnitude) of the
    // real part can take at any phase
    if (obj->color.active())
    {
        obj->color.range = obj->color_range(obj->color, true);
        obj->color.complex_part = ComplexPart::Real;
        obj->color.synced_harmonic = true;
    }
    viewer_log.info("{}: complex fields as {} time steps per period (f = {:.4g} Hz{})", obj->name, steps_per_period,
                    reader->frequency(), harmonic_frequency(*obj->mesh) > 0 ? "" : ", none given");
    if (m_timeline.sync)
    {
        // Joins the shared timeline (at its time) on the next update_time_series(); plays at
        // its own pace if it is the only time series.
        if (!std::any_of(m_objects.begin(), m_objects.end(),
                         [&](const auto& o) { return o.get() != obj && o->has_time_series(); }))
        {
            m_timeline.fps = obj->time_series->fps;
            m_timeline.loop = true;
        }
        m_timeline.playing = true;
    }
    return show_step(*obj, 0);
}

void Scene::stop_harmonic(ObjectId id)
{
    SceneObject* obj = find(id);
    if (!obj || !obj->time_series || !obj->time_series->harmonic)
    {
        return;
    }
    auto reader = std::static_pointer_cast<HarmonicSeriesReader>(obj->time_series->reader);
    obj->mesh = reader->source();
    obj->time_series.reset();
    update_mesh_fields_info(obj->info, describe_fields(*obj->mesh));
    if (obj->color.active() && !find_fields(*obj->mesh, *obj->color.association, obj->color.field).empty())
    {
        obj->color.range = data_range(*obj->mesh, obj->color);
    }
    replace_scalars(*obj);
    ++obj->version;
}

bool Scene::playing(const SceneObject& obj) const
{
    return obj.has_time_series() && (m_timeline.sync ? m_timeline.playing : obj.time_series->playing);
}

bool Scene::time_series_playing() const
{
    return std::any_of(m_objects.begin(), m_objects.end(), [this](const auto& o) { return playing(*o); });
}

bool Scene::set_timeline_step(size_t step)
{
    if (step >= m_timeline.num_steps())
    {
        return false;
    }
    m_timeline.current_step = step;
    bool ok = true;
    for (auto& obj : m_objects)
    {
        if (obj->has_time_series())
        {
            ok &= show_step(*obj, obj->time_series->step_at(timeline_time_for(*obj)));
        }
    }
    return ok;
}

double Scene::timeline_time_for(const SceneObject& obj) const
{
    const double t = m_timeline.current_time();
    const auto& ts = *obj.time_series;
    switch (m_timeline.axis)
    {
    case TimelineAxis::Phase:
        return t;
    case TimelineAxis::Progress:
        if (ts.harmonic || ts.times.size() < 2)
        {
            return t; // one period over the timeline
        }
        return ts.times.front() + t * (ts.times.back() - ts.times.front());
    case TimelineAxis::Time:
        break;
    }
    if (!ts.harmonic)
    {
        return t;
    }
    // a harmonic animation among real times: its phase at t, or without a frequency the timeline's
    // progress
    if (ts.frequency > 0.0)
    {
        return t * ts.frequency;
    }
    return m_timeline.num_steps() > 0 ? double(m_timeline.current_step) / double(m_timeline.num_steps()) : 0.0;
}

namespace
{
// Whether time ranges [a0, a1] and [b0, b1] are the same, up to 1 % of their extent (step times of
// two results of one simulation, written with a little rounding).
bool same_range(double a0, double a1, double b0, double b1)
{
    const double tol = 0.01 * std::max({std::abs(a1 - a0), std::abs(b1 - b0), 1e-300});
    return std::abs(a0 - b0) <= tol && std::abs(a1 - b1) <= tol;
}
} // namespace

void Scene::sync_timeline()
{
    if (!m_timeline.sync)
    {
        m_timeline_key.clear(); // rebuilt (and the objects moved to its time) once sync is back on
        m_timeline.playing = false;
        return;
    }
    std::vector<std::pair<ObjectId, size_t>> key;
    for (const auto& obj : m_objects)
    {
        if (obj->has_time_series())
        {
            key.emplace_back(obj->id, obj->time_series->num_steps());
        }
    }
    if (key == m_timeline_key)
    {
        return;
    }
    m_timeline_key = std::move(key);

    const bool had_times = !m_timeline.times.empty();
    const TimelineAxis old_axis = m_timeline.axis;
    const double t = m_timeline.current_time();

    // Which axis (TimelineAxis): real times if the series of real times share their range,
    // the phase with harmonic animations only, else the progress.
    std::vector<const SceneObject::TimeSeriesState*> real, harmonic;
    for (const auto& obj : m_objects)
    {
        if (obj->has_time_series())
        {
            (obj->time_series->harmonic ? harmonic : real).push_back(&*obj->time_series);
        }
    }
    if (real.empty())
    {
        m_timeline.axis = TimelineAxis::Phase;
    }
    else
    {
        const bool shared = std::all_of(real.begin(), real.end(), [&](const auto* s) {
            return same_range(s->times.front(), s->times.back(), real[0]->times.front(), real[0]->times.back());
        });
        m_timeline.axis = shared ? TimelineAxis::Time : TimelineAxis::Progress;
    }

    std::vector<double> times;
    for (const auto* s : real)
    {
        if (m_timeline.axis == TimelineAxis::Time)
        {
            times.insert(times.end(), s->times.begin(), s->times.end());
        }
        else // progress: first step 0, last step 1
        {
            const double t0 = s->times.front(), span = s->times.back() - s->times.front();
            for (double st : s->times)
            {
                times.push_back(span > 0.0 ? (st - t0) / span : 0.0);
            }
        }
    }
    if (m_timeline.axis != TimelineAxis::Time)
    {
        for (const auto* s : harmonic)
        {
            times.insert(times.end(), s->times.begin(), s->times.end()); // phases 0 <= t < 1
        }
    }
    std::sort(times.begin(), times.end());
    const double eps = times.empty() ? 0.0 : 1e-9 * std::max(1.0, std::abs(times.back() - times.front()));
    times.erase(std::unique(times.begin(), times.end(), [eps](double a, double b) { return b - a <= eps; }),
                times.end());
    m_timeline.times = std::move(times);
    if (m_timeline.times.empty())
    {
        m_timeline.current_step = 0;
        m_timeline.playing = false;
        return;
    }
    set_timeline_step(had_times && old_axis == m_timeline.axis ? m_timeline.step_at(t) : 0);
}

bool Scene::downstream_busy(ObjectId id) const
{
    for (ObjectId dep : dependents(id))
    {
        if (const FilterNode* f = find_filter(dep); f && f->running())
        {
            return true;
        }
    }
    return false;
}

namespace
{

// The step a playing transport moves to after `dt` more seconds, if one is due. Stops playback
// at the end unless it loops.
std::optional<size_t> advance(Transport& t, float dt)
{
    const double period = 1.0 / double(std::max(t.fps, 0.1f));
    t.accumulator += double(dt);
    if (t.accumulator < period)
    {
        return std::nullopt;
    }
    t.accumulator = std::fmod(t.accumulator, period);
    if (t.current_step + 1 < t.num_steps())
    {
        return t.current_step + 1;
    }
    if (t.loop)
    {
        return 0;
    }
    t.playing = false;
    return std::nullopt;
}

} // namespace

bool Scene::update_time_series(float dt)
{
    sync_timeline();
    bool any_playing = false;
    for (auto& obj_ptr : m_objects)
    {
        SceneObject& obj = *obj_ptr;
        if (!obj.has_time_series())
        {
            continue;
        }
        const bool obj_playing = playing(obj);
        auto& stats = obj.time_series->playback_stats;
        stats.seconds += obj_playing ? double(dt) : 0.0;
        if (stats.steps > 0 && stats.seconds > 0.0 && (!obj_playing || stats.seconds >= 10.0))
        {
            viewer_log.info("{}: played {} steps in {:.1f} s ({} read from disk, {:.1f} ms per step)", obj.name,
                            stats.steps, stats.seconds, stats.loads, stats.ms / double(stats.steps));
            stats = {};
        }
        if (!obj_playing)
        {
            stats = {};
            continue;
        }
        any_playing = true;
        // Pause advancing while a downstream filter is still busy computing the current step.
        if (m_timeline.sync || downstream_busy(obj.id) || reading(obj))
        {
            continue;
        }
        if (const auto next = advance(*obj.time_series, dt))
        {
            show_step(obj, *next);
        }
    }
    if (m_timeline.sync && any_playing)
    {
        const bool busy = std::any_of(m_objects.begin(), m_objects.end(), [this](const auto& o) {
            return o->has_time_series() && (downstream_busy(o->id) || reading(*o));
        });
        if (!busy)
        {
            if (const auto next = advance(m_timeline, dt))
            {
                set_timeline_step(*next);
            }
        }
    }
    return any_playing;
}

SceneObject* Scene::first_time_series_object()
{
    for (auto& obj : m_objects)
    {
        if (obj->has_time_series())
        {
            return obj.get();
        }
    }
    return nullptr;
}

const SceneObject* Scene::first_time_series_object() const
{
    for (const auto& obj : m_objects)
    {
        if (obj->has_time_series())
        {
            return obj.get();
        }
    }
    return nullptr;
}

void Scene::update_topology(SceneObject& obj, const RenderSettings& settings)
{
    if (settings.labels.needs_topology() && obj.visible && !obj.topology && !obj.pending_topology.valid())
    {
        obj.topology_progress = std::make_shared<JobProgress>("Topology: " + obj.name);
        obj.pending_topology = std::async(std::launch::async, [mesh = obj.mesh, name = obj.name,
                                                               progress = obj.topology_progress] {
            const auto start = std::chrono::steady_clock::now();
            proc::MeshTopology t =
                proc::build_topology(*mesh, [&](std::string_view stage, float f) { progress->set(stage, f); });
            viewer_log.info("{}: topology in {:.0f} ms ({} elements, {} faces, {} edges, {} nodes)", name,
                            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count(),
                            t.num_elements(), t.num_faces(), t.num_edges(), t.num_nodes());
            return t;
        });
    }
    if (is_ready(obj.pending_topology))
    {
        try
        {
            obj.topology = std::make_shared<const proc::MeshTopology>(obj.pending_topology.get());
        }
        catch (const std::exception& e)
        {
            viewer_log.error("{}: topology failed: {}", obj.name, e.what());
        }
        obj.topology_progress.reset();
    }
    // Face ids of the geometry sets (cheap, but O(faces): in the background too).
    // (Only the explicit boundary needs them; the per-cell geometry knows them from its structure.)
    GeometrySet& g = obj.boundary;
    if (obj.topology && g)
    {
        if (!g.face_ids && !g.pending_face_ids.valid())
        {
            g.pending_face_ids = std::async(std::launch::async, [topology = obj.topology, geometry = g.cpu] {
                return geometry->compute_face_ids(*topology);
            });
        }
        if (is_ready(g.pending_face_ids))
        {
            try
            {
                g.face_ids = std::make_shared<const std::vector<uint32_t>>(g.pending_face_ids.get());
            }
            catch (const std::exception& e)
            {
                viewer_log.error("{}: face id lookup failed: {}", obj.name, e.what());
            }
        }
    }
}

std::vector<JobProgress::Snapshot> Scene::jobs() const
{
    std::vector<JobProgress::Snapshot> result;
    const auto add = [&](const JobProgress& progress) {
        if (progress.visible())
        {
            result.push_back(progress.snapshot());
        }
    };
    for (const auto& job : m_imports)
    {
        if (!job.given_up)
        {
            add(*job.progress);
        }
    }
    for (const auto& obj : m_objects)
    {
        if (obj->pending_cells.valid() && obj->cells_progress)
        {
            add(*obj->cells_progress);
        }
        if (obj->pending_topology.valid() && obj->topology_progress)
        {
            add(*obj->topology_progress);
        }
    }
    for (const auto& node : m_filters)
    {
        if (node->running() && node->progress)
        {
            add(*node->progress);
        }
    }
    return result;
}

bool Scene::busy() const
{
    if (!m_imports.empty())
    {
        return true;
    }
    for (const auto& obj : m_objects)
    {
        if (obj->pending_cells.valid() || obj->pending_topology.valid() || obj->boundary.pending_face_ids.valid())
        {
            return true;
        }
    }
    for (const auto& node : m_filters)
    {
        if (node->running())
        {
            return true;
        }
    }
    return false;
}

SceneObject* Scene::find(ObjectId id)
{
    for (auto& obj : m_objects)
    {
        if (obj->id == id)
        {
            return obj.get();
        }
    }
    return nullptr;
}

const SceneObject* Scene::find(ObjectId id) const
{
    for (const auto& obj : m_objects)
    {
        if (obj->id == id)
        {
            return obj.get();
        }
    }
    return nullptr;
}

void Scene::remove(ObjectId id)
{
    const std::vector<ObjectId> doomed = dependents(id);
    auto is_doomed = [&](ObjectId x) { return std::find(doomed.begin(), doomed.end(), x) != doomed.end(); };
    m_ctx.wait_idle(); // buffers may still be used by frames in flight
    for (auto& node : m_filters)
    {
        if (is_doomed(node->id) && node->running())
        {
            node->job.wait(); // a job holds shared data only, but let it end before its node goes
        }
    }
    std::erase_if(m_objects, [&](const auto& obj) { return is_doomed(obj->id); });
    std::erase_if(m_glyphs, [&](const auto& g) { return is_doomed(g->id); });
    std::erase_if(m_marks, [&](const auto& m) { return is_doomed(m->id); });
    std::erase_if(m_filters, [&](const auto& f) { return is_doomed(f->id); });
    // A removed output leaves an empty slot in its (surviving) filter, so dependents() does not
    // count it again when the filter is removed later. A rerun of the filter recreates it.
    for (auto& node : m_filters)
    {
        for (ObjectId& out : node->outputs)
        {
            out = is_doomed(out) ? 0 : out;
        }
    }
}

void Scene::clear()
{
    m_ctx.wait_idle();
    for (auto& node : m_filters)
    {
        if (node->running())
        {
            node->job.wait();
        }
    }
    m_filters.clear();
    m_glyphs.clear();
    m_marks.clear();
    m_objects.clear();
}

std::vector<DrawItem> Scene::draw_items(const View& view) const
{
    const RenderSettings& settings = view.settings;
    std::vector<DrawItem> items;
    for (const auto& obj : m_objects)
    {
        if (!view.shows(obj->id, obj->visible))
        {
            continue;
        }
        DrawItem item;
        const bool use_cells = obj->shows_cells(settings);
        if (use_cells)
        {
            item.cells = obj->cells.gpu.get();
            item.faces = obj->cells.cpu;
        }
        else if (obj->boundary)
        {
            item.mesh = obj->boundary.gpu.get();
            item.faces = obj->boundary.cpu;
        }
        else
        {
            continue;
        }
        item.model = obj->model.cast<double>();
        item.visible_blocks = obj->block_visible;
        item.object = obj->id;
        const ColorBy& c = view.color_of(obj->id, obj->color);
        item.color_map = c.block_colors ? DrawItem::block_colors : DrawItem::solid_color;
        if (c.active())
        {
            const GeometrySet::CachedScalars* boundary = use_cells ? nullptr : obj->boundary.find_scalars(c);
            const VkDescriptorSet cell_set = use_cells ? obj->cells.find_scalars(c) : VK_NULL_HANDLE;
            if ((use_cells && cell_set != VK_NULL_HANDLE) || (!use_cells && boundary != nullptr))
            {
                if (boundary)
                {
                    item.display_scalars = &boundary->display;
                    item.surface_scalars = boundary->corners.valid() ? &boundary->corners : nullptr;
                }
                item.one_value_per_face = *c.association == FieldAssociation::Cell;
                item.cell_descriptor = cell_set;
                item.color_map = static_cast<int>(c.color_map);
                item.range_min = c.range.valid() ? float(c.range.min) : 0.0f;
                item.range_max = c.range.valid() ? float(c.range.max) : 1.0f;
            }
        }
        items.push_back(std::move(item));
    }
    return items;
}

std::vector<LabelSource> Scene::label_sources(const View& view) const
{
    const RenderSettings& settings = view.settings;
    std::vector<LabelSource> sources;
    for (const auto& obj : m_objects)
    {
        if (!view.shows(obj->id, obj->visible))
        {
            continue;
        }
        LabelSource s;
        if (obj->shows_cells(settings))
        {
            s.faces = obj->cells.cpu;
        }
        else if (obj->boundary)
        {
            s.faces = obj->boundary.cpu;
            s.face_ids = obj->boundary.face_ids;
        }
        else
        {
            continue;
        }
        s.mesh = obj->mesh;
        s.origin = obj->origin;
        s.model = obj->model;
        s.visible_blocks = obj->block_visible;
        s.topology = obj->topology;
        s.object = obj->id;
        sources.push_back(std::move(s));
    }
    return sources;
}

namespace
{

// (Re)builds `sel` for `items` (all of one kind) unless it is up to date.
void update_selection_geometry(const VulkanContext& ctx, const SceneObject& obj, SceneObject::SelectionGeometry& sel,
                               std::vector<SelectionItem> items, proc::TopologyMode mode)
{
    if (sel.key == items)
    {
        return;
    }
    sel.key = std::move(items);
    if (sel.geometry)
    {
        ctx.wait_idle(); // the old buffers may still be used by frames in flight
    }
    sel.geometry = {};
    if (sel.key.empty())
    {
        return;
    }

    std::vector<proc::CellRef> cells;
    for (const auto& item : sel.key)
    {
        if (item.block >= obj.mesh->cell_blocks.size())
        {
            continue;
        }
        if (item.kind == SelectionItem::Kind::Cell)
        {
            cells.push_back({item.block, item.cell});
        }
        else
        {
            for (uint64_t c = 0; c < proc::num_cells(obj.mesh->cell_blocks[item.block]); ++c)
            {
                cells.push_back({item.block, c});
            }
        }
    }
    try
    {
        auto cpu = std::make_shared<const MeshGeometry>(
            build_mesh_geometry(proc::extract_cells(*obj.mesh, cells), mode, obj.origin));
        sel.geometry.gpu = std::make_unique<GpuMesh>(ctx, *cpu);
        sel.geometry.cpu = std::move(cpu);
    }
    catch (const std::exception& e)
    {
        viewer_log.error("{}: highlight geometry failed: {}", obj.name, e.what());
    }
}

} // namespace

MarkSet& Scene::add_marks(ObjectId object, MarkSet set)
{
    SceneObject* obj = find(object);
    if (!obj)
    {
        throw std::invalid_argument("marks: no such mesh");
    }
    const proc::Mesh64& mesh = *obj->mesh;
    const size_t num_points = mesh.points.size() / 3;
    auto check_node = [&](uint64_t n) {
        if (n >= num_points)
        {
            throw std::out_of_range("node " + std::to_string(n) + " of " + obj->name + " does not exist (" +
                                    std::to_string(num_points) + " nodes)");
        }
    };
    auto local = [&](uint64_t n) {
        const Eigen::Vector3d p = proc::point(mesh, int64_t(n)) - obj->origin;
        return std::array<float, 3>{float(p.x()), float(p.y()), float(p.z())};
    };
    set.id = m_next_id++;
    set.object = object;
    std::vector<WireVertex> vertices;
    if (set.kind == MarkSet::Kind::Nodes)
    {
        for (uint64_t n : set.nodes)
        {
            check_node(n);
            const auto p = local(n);
            vertices.push_back({p, p, p}); // center = position: not shrunk
        }
    }
    else if (set.kind == MarkSet::Kind::Edges)
    {
        for (const auto& [a, b] : set.edges)
        {
            check_node(a);
            check_node(b);
            const auto pa = local(a), pb = local(b);
            vertices.push_back({pa, pa, pb});
            vertices.push_back({pb, pb, pa});
        }
    }
    else if (set.kind == MarkSet::Kind::Faces)
    {
        // a triangle mesh on the mesh's points: each face fanned out from its first corner
        proc::Mesh64 faces;
        faces.points = mesh.points;
        std::vector<int64_t> connectivity;
        for (const auto& loop : set.faces)
        {
            if (loop.size() < 3)
            {
                throw std::invalid_argument("a face needs at least 3 nodes");
            }
            for (uint64_t n : loop)
            {
                check_node(n);
            }
            for (size_t k = 1; k + 1 < loop.size(); ++k)
            {
                connectivity.insert(connectivity.end(), {int64_t(loop[0]), int64_t(loop[k]), int64_t(loop[k + 1])});
            }
        }
        if (!connectivity.empty())
        {
            proc::Mesh64::CellBlock block;
            block.element_type = elements::Triangle;
            block.connectivity = std::move(connectivity);
            faces.cell_blocks.push_back(std::move(block));
            auto cpu = std::make_shared<const MeshGeometry>(
                build_mesh_geometry(faces, proc::TopologyMode::Boundary, obj->origin));
            set.geometry.gpu = std::make_unique<GpuMesh>(m_ctx, *cpu);
            set.geometry.cpu = std::move(cpu);
        }
    }
    else
    {
        for (const proc::CellRef& c : set.cells)
        {
            if (c.block >= mesh.cell_blocks.size() || c.cell >= proc::num_cells(mesh.cell_blocks[c.block]))
            {
                throw std::out_of_range("cell " + std::to_string(c.cell) + " of block " + std::to_string(c.block) +
                                        " of " + obj->name + " does not exist");
            }
        }
        if (!set.cells.empty())
        {
            auto cpu = std::make_shared<const MeshGeometry>(build_mesh_geometry(
                proc::extract_cells(mesh, set.cells), proc::TopologyMode::Boundary, obj->origin));
            set.geometry.gpu = std::make_unique<GpuMesh>(m_ctx, *cpu);
            set.geometry.cpu = std::move(cpu);
        }
    }
    if (!vertices.empty())
    {
        set.vertices = Buffer::create_device_local(m_ctx, std::span<const WireVertex>(vertices),
                                                   VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);
        set.vertex_count = uint32_t(vertices.size());
    }
    m_marks.push_back(std::make_unique<MarkSet>(std::move(set)));
    return *m_marks.back();
}

MarkSet* Scene::find_marks(ObjectId id)
{
    for (auto& m : m_marks)
    {
        if (m->id == id)
        {
            return m.get();
        }
    }
    return nullptr;
}

const MarkSet* Scene::find_marks(ObjectId id) const
{
    return const_cast<Scene*>(this)->find_marks(id);
}

std::vector<MarkItem> Scene::mark_items(const View& view) const
{
    std::vector<MarkItem> items;
    for (const auto& m : m_marks)
    {
        const SceneObject* obj = find(m->object);
        if (!obj || !view.shows(m->id, m->visible) || m->vertex_count == 0)
        {
            continue;
        }
        MarkItem item;
        item.vertices = &m->vertices;
        item.count = m->vertex_count;
        item.edges = m->kind == MarkSet::Kind::Edges;
        item.color = m->color;
        item.size = m->size;
        item.model = obj->model.cast<double>();
        item.object = obj->id;
        items.push_back(item);
    }
    return items;
}

std::vector<HighlightItem> Scene::highlight_items(const Selection& selection, const View& view)
{
    const RenderSettings& settings = view.settings;
    std::vector<HighlightItem> items;
    for (auto& obj_ptr : m_objects)
    {
        SceneObject& obj = *obj_ptr;
        std::vector<SelectionItem> cells, blocks;
        bool whole = false;
        for (const auto& item : selection.items)
        {
            if (item.object != obj.id)
            {
                continue;
            }
            const bool block_shown = item.block >= obj.block_visible.size() || obj.block_visible[item.block];
            if (item.kind == SelectionItem::Kind::Object)
            {
                whole = true;
            }
            else if (block_shown)
            {
                (item.kind == SelectionItem::Kind::Cell ? cells : blocks).push_back(item);
            }
        }
        if (!view.shows(obj.id, obj.visible))
        {
            continue;
        }
        if (!whole && cells.empty() && blocks.empty())
        {
            update_selection_geometry(m_ctx, obj, obj.selected_blocks, {}, proc::TopologyMode::Boundary);
            update_selection_geometry(m_ctx, obj, obj.selected_cells, {}, proc::TopologyMode::PerCell);
            continue;
        }

        auto add_range = [&](const GeometrySet& set, uint32_t first, uint32_t count) {
            if (set && count > 0)
            {
                items.push_back({.mesh = set.gpu.get(),
                                 .model = obj.model.cast<double>(),
                                 .first_index = first,
                                 .index_count = count,
                                 .object = obj.id});
            }
        };
        auto add_cells = [&](int block) {
            HighlightItem h;
            h.model = obj.model.cast<double>();
            h.cells = obj.cells.gpu.get();
            h.block = block;
            h.object = obj.id;
            h.visible_blocks = obj.block_visible;
            items.push_back(h);
        };
        const bool per_cell = obj.shows_cells(settings);

        if (whole && per_cell)
        {
            add_cells(-1);
        }
        else if (whole && obj.boundary)
        {
            const auto& ranges = obj.boundary.cpu->blocks;
            for (size_t b = 0; b < ranges.size(); ++b)
            {
                if (b >= obj.block_visible.size() || obj.block_visible[b])
                {
                    add_range(obj.boundary, ranges[b].first_index, ranges[b].index_count);
                }
            }
        }

        // Blocks: in the exploded per-cell geometry every face of the block is
        // there already; otherwise use the block's own outer surface.
        std::sort(blocks.begin(), blocks.end(), [](const auto& a, const auto& b) { return a.block < b.block; });
        if (per_cell)
        {
            for (const auto& item : blocks)
            {
                if (item.block < obj.cells.cpu->blocks().size())
                {
                    add_cells(static_cast<int>(item.block));
                }
            }
            blocks.clear();
        }
        update_selection_geometry(m_ctx, obj, obj.selected_blocks, std::move(blocks), proc::TopologyMode::Boundary);
        if (obj.selected_blocks.geometry)
        {
            add_range(obj.selected_blocks.geometry, 0, obj.selected_blocks.geometry.gpu->triangle_count() * 3);
        }

        // Cells: every face of each selected cell.
        update_selection_geometry(m_ctx, obj, obj.selected_cells, std::move(cells), proc::TopologyMode::PerCell);
        if (obj.selected_cells.geometry)
        {
            add_range(obj.selected_cells.geometry, 0, obj.selected_cells.geometry.gpu->triangle_count() * 3);
        }
    }
    // Marked cells: tinted in their set's color (no outline: that is the selection's).
    for (const auto& m : m_marks)
    {
        const SceneObject* obj = find(m->object);
        if (!obj || !m->geometry || !view.shows(m->id, m->visible))
        {
            continue;
        }
        HighlightItem h;
        h.mesh = m->geometry.gpu.get();
        h.model = obj->model.cast<double>();
        h.index_count = m->geometry.gpu->triangle_count() * 3;
        h.fill = m->color;
        h.object = obj->id;
        items.push_back(h);
    }
    return items;
}

std::optional<std::pair<Eigen::Vector3f, float>> Scene::selection_bounds(const Selection& selection) const
{
    proc::Aabb world;
    auto add_box = [&](const SceneObject& obj, const proc::Aabb& box) {
        if (!box.valid())
        {
            return;
        }
        for (int corner = 0; corner < 8; ++corner)
        {
            const Eigen::Vector3d p((corner & 1) ? box.max.x() : box.min.x(), (corner & 2) ? box.max.y() : box.min.y(),
                                    (corner & 4) ? box.max.z() : box.min.z());
            const Eigen::Vector3f local = (p - obj.origin).cast<float>();
            world.extend((obj.model * local.homogeneous()).head<3>().cast<double>());
        }
    };
    for (const SelectionItem& item : selection.items)
    {
        if (const MarkSet* marks = find_marks(item.object))
        {
            // marked nodes / edges / faces / cells: the box of their nodes
            const SceneObject* owner = find(marks->object);
            if (!owner || !owner->mesh)
            {
                continue;
            }
            proc::Aabb box;
            auto node = [&](uint64_t n) {
                if (n < owner->mesh->points.size() / 3)
                {
                    box.extend(proc::point(*owner->mesh, int64_t(n)));
                }
            };
            std::ranges::for_each(marks->nodes, node);
            for (const auto& [a, b] : marks->edges)
            {
                node(a);
                node(b);
            }
            for (const auto& loop : marks->faces)
            {
                std::ranges::for_each(loop, node);
            }
            if (!marks->cells.empty())
            {
                const proc::Aabb cells = proc::compute_bounds(*owner->mesh, marks->cells);
                if (cells.valid())
                {
                    box.extend(cells.min);
                    box.extend(cells.max);
                }
            }
            add_box(*owner, box);
            continue;
        }
        const SceneObject* obj = find(item.object);
        if (!obj || !obj->mesh)
        {
            continue; // glyph sets and filters have no bounds of their own
        }
        if (item.kind == SelectionItem::Kind::Object)
        {
            add_box(*obj, obj->info.bounds);
            continue;
        }
        if (item.block >= obj->mesh->cell_blocks.size())
        {
            continue;
        }
        if (item.kind == SelectionItem::Kind::Block)
        {
            add_box(*obj, proc::compute_bounds(*obj->mesh, size_t{item.block}));
        }
        else if (item.cell < proc::num_cells(obj->mesh->cell_blocks[item.block]))
        {
            const proc::CellRef cell{item.block, item.cell};
            add_box(*obj, proc::compute_bounds(*obj->mesh, std::span(&cell, 1)));
        }
    }
    if (!world.valid())
    {
        return std::nullopt;
    }
    return std::pair{world.center().cast<float>(), float(world.radius())};
}

SceneObject* Scene::colored_object(const View& view, const Selection& selection)
{
    SceneObject* selected = selection.primary() ? find(selection.primary()->object) : nullptr;
    if (selected && view.shows(selected->id, selected->visible))
    {
        return selected;
    }
    SceneObject* sole = nullptr;
    for (const auto& obj : m_objects)
    {
        if (view.shows(obj->id, obj->visible))
        {
            if (sole)
            {
                return selected; // multiple visible: fall back to selection (may be null)
            }
            sole = obj.get();
        }
    }
    return sole ? sole : selected;
}

SceneObject* Scene::time_object(const View& view, const Selection& selection)
{
    if (SceneObject* c = colored_object(view, selection); c && c->has_time_series() && view.shows(c->id, c->visible))
    {
        return c;
    }
    for (const auto& obj : m_objects)
    {
        if (obj->has_time_series() && view.shows(obj->id, obj->visible))
        {
            return obj.get();
        }
    }
    return nullptr;
}

std::optional<std::pair<Eigen::Vector3f, float>> Scene::bounds(const View* view) const
{
    std::vector<std::pair<Eigen::Vector3f, float>> spheres;
    for (const auto& obj : m_objects)
    {
        if ((view ? view->shows(obj->id, obj->visible) : obj->visible) && obj->info.bounds.valid())
        {
            spheres.emplace_back(obj->world_center(), obj->world_radius());
        }
    }
    return around(spheres);
}

std::optional<std::pair<Eigen::Vector3f, float>> Scene::around(
    std::span<const std::pair<Eigen::Vector3f, float>> spheres)
{
    if (spheres.empty())
    {
        return std::nullopt;
    }
    Eigen::Vector3f lo = Eigen::Vector3f::Constant(std::numeric_limits<float>::infinity());
    Eigen::Vector3f hi = -lo;
    for (const auto& [c, r] : spheres)
    {
        lo = lo.cwiseMin(c - Eigen::Vector3f::Constant(r));
        hi = hi.cwiseMax(c + Eigen::Vector3f::Constant(r));
    }
    const Eigen::Vector3f center = 0.5f * (lo + hi);
    float radius = 0.0f;
    for (const auto& [c, r] : spheres)
    {
        radius = std::max(radius, (c - center).norm() + r);
    }
    return std::make_pair(center, radius);
}

} // namespace mesh_tools::viewer

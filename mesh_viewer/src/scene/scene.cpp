#include "scene.hpp"

#include "app/viewer_log.hpp"
#include "core/subset.hpp"
#include "geometry_builder.hpp"
#include "render/render_settings.hpp"
#include "vulkan/context.hpp"

#include <algorithm>
#include <chrono>
#include <limits>

namespace mesh_tools::viewer
{

namespace
{
template <typename T> bool is_ready(const std::future<T>& f)
{
    return f.valid() && f.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
}
} // namespace

// =============================================================================
// SceneObject
// =============================================================================

const GeometrySet& SceneObject::displayed(const RenderSettings& settings) const
{
    // Until the per-cell geometry is ready, the boundary is shrunk instead
    // (its faces carry their owning cell centers, so this is a good preview).
    return settings.exploded() && cells ? cells : boundary;
}

void SceneObject::set_color_by(std::optional<FieldAssociation> association, const std::string& field, int component)
{
    color.association = association;
    color.block_colors = false;
    color.field = association ? field : std::string();
    color.component = component;
    color.complex_part = ComplexPart::Magnitude;
    color.range = association ? data_range(*mesh, color) : ValueRange{};
}

void SceneObject::set_solid_coloring(bool block_colors)
{
    set_color_by(std::nullopt, {}, magnitude_component);
    color.block_colors = block_colors;
}

Eigen::Vector3f SceneObject::world_center() const
{
    const Eigen::Vector3d local =
        info.bounds.valid() ? Eigen::Vector3d(info.bounds.center() - origin) : Eigen::Vector3d::Zero();
    const Eigen::Vector4f p = model * Eigen::Vector4f(float(local.x()), float(local.y()), float(local.z()), 1.0f);
    return p.head<3>();
}

float SceneObject::world_radius() const
{
    return info.bounds.valid() ? float(info.bounds.radius()) : 0.0f;
}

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

Scene::ImportResult Scene::prepare(std::string name, std::filesystem::path source, proc::Mesh64 mesh)
{
    ImportResult r;
    r.name = std::move(name);
    r.source = std::move(source);
    r.info = describe_mesh(mesh);
    r.origin = r.info.bounds.valid() ? r.info.bounds.center() : Eigen::Vector3d::Zero();
    r.boundary = build_geometry(mesh, proc::TopologyMode::Boundary, r.origin);
    r.mesh = std::make_shared<const proc::Mesh64>(std::move(mesh));
    return r;
}

void Scene::import_file(const std::filesystem::path& path)
{
    viewer_log.info("Loading {} ...", path.string());
    m_imports.push_back(std::async(std::launch::async, [path] {
        const auto start = std::chrono::steady_clock::now();
        ImportResult r = prepare(path.filename().string(), path, load_mesh_file(path));
        const auto ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count();
        viewer_log.info("{}: read and prepared in {} ms", r.name, ms);
        return r;
    }));
}

SceneObject& Scene::add_mesh(std::string name, proc::Mesh64 mesh, const Eigen::Vector3d& offset)
{
    SceneObject& obj = add_prepared(prepare(std::move(name), {}, std::move(mesh)));
    const Eigen::Vector3d t = obj.origin + offset;
    obj.model.block<3, 1>(0, 3) = Eigen::Vector3f(float(t.x()), float(t.y()), float(t.z()));
    return obj;
}

SceneObject& Scene::add_prepared(ImportResult&& r)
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

    for (const auto& block : obj->info.blocks)
        if (!block.supported)
            viewer_log.warning("{}: block '{}' ({}) is not supported yet and is not displayed.", obj->name, block.name,
                               block.element_type);

    viewer_log.info("{}: {} points, {} cells in {} block(s); surface: {} triangles, {} edges", obj->name,
                    obj->info.num_points, obj->info.num_cells, obj->info.blocks.size(),
                    obj->boundary.gpu->triangle_count(), obj->boundary.gpu->edge_count());

    m_objects.push_back(std::move(obj));
    return *m_objects.back();
}

std::vector<ObjectId> Scene::update(const RenderSettings& settings)
{
    std::vector<ObjectId> added;

    // Finished imports.
    for (auto it = m_imports.begin(); it != m_imports.end();)
    {
        if (!is_ready(*it))
        {
            ++it;
            continue;
        }
        try
        {
            added.push_back(add_prepared(it->get()).id);
        }
        catch (const std::exception& e)
        {
            viewer_log.error("Import failed: {}", e.what());
        }
        it = m_imports.erase(it);
    }

    for (auto& obj : m_objects)
    {
        // Scalars for color mapping, per geometry, whenever the colored values change.
        for (GeometrySet* g : {&obj->boundary, &obj->cells})
            if (*g && obj->color.active() && !(g->scalars_for && g->scalars_for->same_values(obj->color)))
            {
                g->gpu->set_scalars(m_ctx, vertex_scalars(*obj->mesh, *g->cpu, obj->color));
                g->scalars_for = obj->color;
            }

        // Per-cell geometry for the exploded view: start as soon as explode is
        // switched on (so it is ready when the animation ends), keep once built.
        if (settings.explode.active() && !obj->cells && !obj->pending_cells.valid())
        {
            viewer_log.info("{}: building per-cell geometry for the exploded view ...", obj->name);
            obj->pending_cells = std::async(std::launch::async, [mesh = obj->mesh, origin = obj->origin] {
                return build_geometry(*mesh, proc::TopologyMode::PerCell, origin);
            });
        }
        if (is_ready(obj->pending_cells))
        {
            try
            {
                auto cpu = std::make_shared<const MeshGeometry>(obj->pending_cells.get());
                obj->cells.gpu = std::make_unique<GpuMesh>(m_ctx, *cpu);
                obj->cells.cpu = std::move(cpu);
            }
            catch (const std::exception& e)
            {
                viewer_log.error("{}: per-cell geometry failed: {}", obj->name, e.what());
            }
        }
    }
    return added;
}

bool Scene::busy() const
{
    if (!m_imports.empty())
        return true;
    for (const auto& obj : m_objects)
        if (obj->pending_cells.valid())
            return true;
    return false;
}

SceneObject* Scene::find(ObjectId id)
{
    for (auto& obj : m_objects)
        if (obj->id == id)
            return obj.get();
    return nullptr;
}

const SceneObject* Scene::find(ObjectId id) const
{
    for (const auto& obj : m_objects)
        if (obj->id == id)
            return obj.get();
    return nullptr;
}

void Scene::remove(ObjectId id)
{
    m_ctx.wait_idle(); // buffers may still be used by frames in flight
    std::erase_if(m_objects, [id](const auto& obj) { return obj->id == id; });
}

void Scene::clear()
{
    m_ctx.wait_idle();
    m_objects.clear();
}

std::vector<DrawItem> Scene::draw_items(const RenderSettings& settings) const
{
    std::vector<DrawItem> items;
    for (const auto& obj : m_objects)
    {
        if (!obj->visible)
            continue;
        const GeometrySet& geometry = obj->displayed(settings);
        if (!geometry)
            continue;
        DrawItem item{geometry.gpu.get(), geometry.cpu, obj->model, obj->block_visible, obj->id};
        const ColorBy& c = obj->color;
        item.color_map = c.block_colors ? DrawItem::block_colors : DrawItem::solid_color;
        // Colored once the scalars match (the first frame after a change still shows the old colors).
        if (c.active() && geometry.scalars_for && geometry.scalars_for->same_values(c))
        {
            item.color_map = static_cast<int>(c.color_map);
            item.range_min = c.range.valid() ? float(c.range.min) : 0.0f;
            item.range_max = c.range.valid() ? float(c.range.max) : 1.0f;
        }
        items.push_back(std::move(item));
    }
    return items;
}

namespace
{

// (Re)builds `sel` for `items` (all of one kind) unless it is up to date.
void update_selection_geometry(const VulkanContext& ctx, const SceneObject& obj, SceneObject::SelectionGeometry& sel,
                               std::vector<SelectionItem> items, proc::TopologyMode mode)
{
    if (sel.key == items && (sel.geometry || items.empty()))
        return;
    sel.key = std::move(items);
    if (sel.geometry)
        ctx.wait_idle(); // the old buffers may still be used by frames in flight
    sel.geometry = {};
    if (sel.key.empty())
        return;

    std::vector<proc::CellRef> cells;
    for (const auto& item : sel.key)
    {
        if (item.block >= obj.mesh->cell_blocks.size())
            continue;
        if (item.kind == SelectionItem::Kind::Cell)
            cells.push_back({item.block, item.cell});
        else
            for (uint64_t c = 0; c < proc::num_cells(obj.mesh->cell_blocks[item.block]); ++c)
                cells.push_back({item.block, c});
    }
    try
    {
        auto cpu = std::make_shared<const MeshGeometry>(
            build_geometry(proc::extract_cells(*obj.mesh, cells), mode, obj.origin));
        sel.geometry.gpu = std::make_unique<GpuMesh>(ctx, *cpu);
        sel.geometry.cpu = std::move(cpu);
    }
    catch (const std::exception& e)
    {
        viewer_log.error("{}: highlight geometry failed: {}", obj.name, e.what());
    }
}

} // namespace

std::vector<HighlightItem> Scene::highlight_items(const Selection& selection, const RenderSettings& settings)
{
    std::vector<HighlightItem> items;
    for (auto& obj_ptr : m_objects)
    {
        SceneObject& obj = *obj_ptr;
        std::vector<SelectionItem> cells, blocks;
        bool whole = false;
        for (const auto& item : selection.items)
        {
            if (item.object != obj.id)
                continue;
            const bool block_shown = item.block >= obj.block_visible.size() || obj.block_visible[item.block];
            if (item.kind == SelectionItem::Kind::Object)
                whole = true;
            else if (block_shown)
                (item.kind == SelectionItem::Kind::Cell ? cells : blocks).push_back(item);
        }
        if (!obj.visible)
            continue;
        if (!whole && cells.empty() && blocks.empty())
        {
            update_selection_geometry(m_ctx, obj, obj.selected_blocks, {}, proc::TopologyMode::Boundary);
            update_selection_geometry(m_ctx, obj, obj.selected_cells, {}, proc::TopologyMode::PerCell);
            continue;
        }

        const GeometrySet& g = obj.displayed(settings);
        auto add_range = [&](const GeometrySet& set, uint32_t first, uint32_t count) {
            if (set && count > 0)
                items.push_back({set.gpu.get(), obj.model, first, count});
        };
        const auto& ranges = g ? g.cpu->blocks : std::vector<BlockRange>{};

        if (whole)
            for (size_t b = 0; b < ranges.size(); ++b)
                if (b >= obj.block_visible.size() || obj.block_visible[b])
                    add_range(g, ranges[b].first_index, ranges[b].index_count);

        // Blocks: in the exploded per-cell geometry every face of the block is
        // there already; otherwise use the block's own outer surface.
        std::sort(blocks.begin(), blocks.end(), [](const auto& a, const auto& b) { return a.block < b.block; });
        const bool per_cell = settings.exploded() && obj.cells && &g == &obj.cells;
        if (per_cell)
        {
            for (const auto& item : blocks)
                if (item.block < ranges.size())
                    add_range(g, ranges[item.block].first_index, ranges[item.block].index_count);
            blocks.clear();
        }
        update_selection_geometry(m_ctx, obj, obj.selected_blocks, std::move(blocks), proc::TopologyMode::Boundary);
        if (obj.selected_blocks.geometry)
            add_range(obj.selected_blocks.geometry, 0, obj.selected_blocks.geometry.gpu->triangle_count() * 3);

        // Cells: every face of each selected cell.
        update_selection_geometry(m_ctx, obj, obj.selected_cells, std::move(cells), proc::TopologyMode::PerCell);
        if (obj.selected_cells.geometry)
            add_range(obj.selected_cells.geometry, 0, obj.selected_cells.geometry.gpu->triangle_count() * 3);
    }
    return items;
}

std::optional<std::pair<Eigen::Vector3f, float>> Scene::bounds() const
{
    std::vector<std::pair<Eigen::Vector3f, float>> spheres;
    Eigen::Vector3f lo = Eigen::Vector3f::Constant(std::numeric_limits<float>::infinity());
    Eigen::Vector3f hi = -lo;
    for (const auto& obj : m_objects)
    {
        if (!obj->visible || !obj->info.bounds.valid())
            continue;
        const Eigen::Vector3f c = obj->world_center();
        const float r = obj->world_radius();
        lo = lo.cwiseMin(c - Eigen::Vector3f::Constant(r));
        hi = hi.cwiseMax(c + Eigen::Vector3f::Constant(r));
        spheres.emplace_back(c, r);
    }
    if (spheres.empty())
        return std::nullopt;

    const Eigen::Vector3f center = 0.5f * (lo + hi);
    float radius = 0.0f;
    for (const auto& [c, r] : spheres)
        radius = std::max(radius, (c - center).norm() + r);
    return std::make_pair(center, radius);
}

} // namespace mesh_tools::viewer

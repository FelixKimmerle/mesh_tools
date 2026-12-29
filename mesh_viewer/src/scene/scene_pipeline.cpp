// Scene: the processing pipeline (filters, their outputs, glyph sets).
// See pipeline/filter.hpp for the concepts.

#include "scene.hpp"

#include "app/viewer_log.hpp"
#include "core/field_values.hpp"
#include "harmonic_series.hpp"
#include "pipeline/filters.hpp"
#include "vulkan/context.hpp"

#include <algorithm>
#include <chrono>
#include <deque>
#include <format>

namespace mesh_tools::viewer
{

namespace
{
// The item with `id` in a vector of unique_ptrs (nullptr if there is none).
template <typename Items> auto* find_by_id(Items& items, ObjectId id)
{
    const auto it = std::find_if(items.begin(), items.end(), [id](const auto& item) { return item->id == id; });
    return it == items.end() ? nullptr : it->get();
}

std::string output_name(const FilterNode& node, size_t port)
{
    const auto ports = node.filter->output_ports();
    return node.name + "/" + (port < ports.size() ? ports[port].name : std::to_string(port));
}
} // namespace

GlyphObject* Scene::find_glyphs(ObjectId id)
{
    return find_by_id(m_glyphs, id);
}
const GlyphObject* Scene::find_glyphs(ObjectId id) const
{
    return find_by_id(m_glyphs, id);
}
FilterNode* Scene::find_filter(ObjectId id)
{
    return find_by_id(m_filters, id);
}
const FilterNode* Scene::find_filter(ObjectId id) const
{
    return find_by_id(m_filters, id);
}

bool Scene::contains(ObjectId id) const
{
    return find(id) || find_glyphs(id) || find_filter(id) || find_marks(id);
}

std::string Scene::name_of(ObjectId id) const
{
    if (const auto* o = find(id))
    {
        return o->name;
    }
    if (const auto* g = find_glyphs(id))
    {
        return g->name;
    }
    if (const auto* f = find_filter(id))
    {
        return f->name;
    }
    if (const auto* mk = find_marks(id))
    {
        return mk->label;
    }
    return "?";
}

uint64_t Scene::version_of(ObjectId id) const
{
    if (const auto* o = find(id))
    {
        return o->version;
    }
    if (const auto* g = find_glyphs(id))
    {
        return g->version;
    }
    return 0;
}

std::vector<ObjectId> Scene::dependents(ObjectId id) const
{
    std::vector<ObjectId> result;
    std::deque<ObjectId> todo{id};
    while (!todo.empty())
    {
        const ObjectId x = todo.front();
        todo.pop_front();
        if (std::find(result.begin(), result.end(), x) != result.end())
        {
            continue;
        }
        result.push_back(x);
        if (const FilterNode* f = find_filter(x))
        {
            for (ObjectId out : f->outputs)
            {
                if (out)
                {
                    todo.push_back(out);
                }
            }
        }
        else
        {
            for (const auto& f : m_filters)
            {
                if (std::find(f->inputs.begin(), f->inputs.end(), x) != f->inputs.end())
                {
                    todo.push_back(f->id);
                }
            }
            for (const auto& m : m_marks)
            {
                if (m->object == x)
                {
                    todo.push_back(m->id); // marks go with their mesh
                }
            }
        }
    }
    return result;
}

std::optional<InputData> Scene::input_data(ObjectId id) const
{
    InputData in;
    in.id = id;
    if (const SceneObject* o = find(id))
    {
        in.name = o->name;
        in.kind = DataKind::Mesh;
        in.mesh = o->mesh;
        in.info = &o->info;
        in.boundary = o->boundary.cpu;
        in.cells = o->cells ? o->cells.cpu : o->reusable_cells;
        in.origin = o->origin;
        in.model = o->model;
        return in;
    }
    if (const GlyphObject* g = find_glyphs(id))
    {
        in.name = g->name;
        in.kind = DataKind::Glyphs;
        in.glyphs = g->data;
        in.origin = g->origin;
        in.model = g->model;
        return in;
    }
    return std::nullopt;
}

std::vector<InputData> Scene::filter_inputs(const FilterNode& node) const
{
    std::vector<InputData> inputs;
    for (ObjectId id : node.inputs)
    {
        if (auto in = input_data(id))
        {
            inputs.push_back(std::move(*in));
        }
    }
    return inputs;
}

std::vector<ObjectId> Scene::data_objects(DataKind kind) const
{
    std::vector<ObjectId> ids;
    if (kind == DataKind::Mesh)
    {
        for (const auto& o : m_objects)
        {
            ids.push_back(o->id);
        }
    }
    else
    {
        for (const auto& g : m_glyphs)
        {
            ids.push_back(g->id);
        }
    }
    return ids;
}

ObjectId Scene::add_filter(std::string_view type, ObjectId input)
{
    const FilterType* t = find_filter_type(type);
    if (!t)
    {
        viewer_log.error("Unknown filter type '{}'", type);
        return 0;
    }
    auto node = std::make_unique<FilterNode>();
    node->id = m_next_id++;
    node->filter = t->create();
    int number = 1;
    for (const auto& f : m_filters)
    {
        if (std::string_view(f->filter->type_name()) == type)
        {
            ++number;
        }
    }
    node->name = std::format("{} {}", t->name, number);
    node->inputs.assign(node->filter->input_ports().size(), 0);
    node->outputs.assign(node->filter->output_ports().size(), 0);
    if (!node->inputs.empty())
    {
        node->inputs[0] = input;
    }
    node->filter->init_parameters(filter_inputs(*node));
    viewer_log.info("{}: added on {}", node->name, name_of(input));
    m_filters.push_back(std::move(node));
    return m_filters.back()->id;
}

bool Scene::connect(ObjectId filter, size_t port, ObjectId data)
{
    FilterNode* node = find_filter(filter);
    if (!node || port >= node->inputs.size())
    {
        return false;
    }
    const auto downstream = dependents(filter);
    if (std::find(downstream.begin(), downstream.end(), data) != downstream.end())
    {
        viewer_log.warning("{}: cannot use its own output {} as input (cycle)", node->name, name_of(data));
        return false;
    }
    node->inputs[port] = data;
    node->filter->init_parameters(filter_inputs(*node));
    ++node->params_version;
    return true;
}

void Scene::rename_filter(ObjectId filter, std::string name)
{
    FilterNode* node = find_filter(filter);
    if (!node || name.empty())
    {
        return;
    }
    node->name = std::move(name);
    for (size_t i = 0; i < node->outputs.size(); ++i)
    {
        if (SceneObject* o = find(node->outputs[i]))
        {
            o->name = output_name(*node, i);
        }
        if (GlyphObject* g = find_glyphs(node->outputs[i]))
        {
            g->name = output_name(*node, i);
        }
    }
}

void Scene::touch(ObjectId filter)
{
    if (FilterNode* node = find_filter(filter))
    {
        ++node->params_version;
    }
}

void Scene::update_filters()
{
    for (auto& node_ptr : m_filters)
    {
        FilterNode& node = *node_ptr;

        // Finished run: replace the outputs (downstream filters see new versions and re-run).
        if (is_ready(node.job))
        {
            try
            {
                apply_outputs(node, node.job.get());
                node.error.clear();
            }
            catch (const std::exception& e)
            {
                node.error = e.what();
                viewer_log.error("{}: {}", node.name, e.what());
            }
            node.progress.reset();
        }
        if (node.running())
        {
            continue;
        }

        // (Re-)run when parameters or inputs changed since the last run.
        std::vector<uint64_t> versions;
        bool inputs_ready = true;
        for (ObjectId id : node.inputs)
        {
            versions.push_back(version_of(id));
            inputs_ready &= versions.back() != 0;
        }
        // Wait while an upstream filter is still producing (avoids a run on stale data).
        for (ObjectId id : node.inputs)
        {
            const SceneObject* o = find(id);
            const GlyphObject* g = find_glyphs(id);
            const ObjectId producer = o ? o->producer : (g ? g->producer : 0);
            if (const FilterNode* up = find_filter(producer); up && up->running())
            {
                inputs_ready = false;
            }
        }
        if (node.params_version == node.ran_params_version && versions == node.ran_input_versions)
        {
            continue;
        }
        if (!inputs_ready)
        {
            if (std::find(versions.begin(), versions.end(), 0u) != versions.end())
            {
                node.error = "Input missing: connect a data object in the Properties panel.";
            }
            continue;
        }
        node.ran_params_version = node.params_version;
        node.ran_input_versions = versions;

        const std::vector<InputData> inputs = filter_inputs(node);
        node.error = node.filter->check(inputs);
        if (!node.error.empty())
        {
            continue;
        }
        node.progress = std::make_shared<JobProgress>(node.name);
        // During time series playback filters rerun on every step: keep those out of the info log.
        const bool playback = time_series_playing();
        node.job = std::async(std::launch::async, [job = node.filter->make_job(inputs), progress = node.progress,
                                                   name = node.name, playback, bvh = m_interactive] {
            const auto start = std::chrono::steady_clock::now();
            auto outputs = job(*progress);
            if (bvh) // interactive: output meshes come with their BVH, like imports
            {
                for (OutputData& out : outputs)
                {
                    if (out.mesh)
                    {
                        out.mesh->boundary.build_bvh();
                        if (out.mesh->cells)
                        {
                            out.mesh->cells->build_bvh();
                        }
                    }
                }
            }
            const double ms =
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
            if (playback)
            {
                viewer_log.debug("{}: done in {:.0f} ms", name, ms);
            }
            else
            {
                viewer_log.info("{}: done in {:.0f} ms", name, ms);
            }
            return outputs;
        });
    }
}

void Scene::update_series_range(const FilterNode& node, GlyphObject& g)
{
    // the time series upstream: the input itself, or the input of the filters before it
    const SceneObject* input = node.inputs.empty() ? nullptr : find(node.inputs.front());
    const SceneObject* root = input;
    while (root && !root->time_series && root->producer)
    {
        const FilterNode* producer = find_filter(root->producer);
        root = producer && !producer->inputs.empty() ? find(producer->inputs.front()) : nullptr;
    }
    const auto params = glyph_parameters(*node.filter);
    if (!root || !root->time_series || !params || !g.data)
    {
        g.series_range = {};
        g.series_range_exact = false;
        g.series_key = 0;
        return;
    }
    // new parameters, input or series: start over
    const uint64_t key = std::hash<uint64_t>{}(node.params_version) ^ (std::hash<uint64_t>{}(root->id) << 1) ^
                         (std::hash<const void*>{}(root->time_series->reader.get()) << 2) ^
                         (std::hash<uint64_t>{}(input->id) << 3);
    if (key != g.series_key)
    {
        g.series_key = key;
        g.series_range = {};
        g.series_range_exact = false;
        // an animated complex field read directly: exact over all phases from the complex array
        const auto* harmonic = dynamic_cast<const HarmonicSeriesReader*>(root->time_series->reader.get());
        if (harmonic && input == root)
        {
            const proc::Mesh64& source = *harmonic->source();
            auto add = [&](const auto& fields) {
                if (const auto it = fields.find(params->field); it != fields.end())
                {
                    g.series_range.merge(proc::magnitude_range_over_phases(it->second));
                    g.series_range_exact = true;
                }
            };
            if (params->location == proc::FieldLocation::Point)
            {
                add(source.point_data);
            }
            else
            {
                for (const auto& b : source.cell_blocks)
                {
                    add(b.cell_data);
                }
            }
        }
    }
    if (!g.series_range_exact)
    {
        // a series from a file: the steps seen so far (reading all of them up front would cost a
        // pass over the file; one pass of playback completes it)
        g.series_range.add(g.data->min_magnitude);
        g.series_range.add(g.data->max_magnitude);
    }
}

void Scene::apply_mesh_output(FilterNode& node, size_t port, OutputData& out)
{
    out.mesh->name = output_name(node, port);
    SceneObject* old = find(node.outputs[port]);
    if (!old)
    {
        SceneObject& obj = add_prepared(std::move(*out.mesh), /*prefetch_cells=*/false);
        obj.producer = node.id;
        obj.model = out.model;
        node.outputs[port] = obj.id;
        if (out.hides_input)
        {
            for (ObjectId in : node.inputs)
            {
                if (SceneObject* input = find(in))
                {
                    input->visible = false;
                    obj.color = input->color; // same look as the input it replaces
                    if (obj.color.active())
                    {
                        obj.set_color_by(obj.color.association, obj.color.field, obj.color.component);
                    }
                }
            }
        }
        return;
    }
    // Re-run: new data under the same id, keeping the display state.
    m_ctx.wait_idle();
    std::unique_ptr<SceneObject> obj = make_object(std::move(*out.mesh));
    obj->id = old->id;
    obj->producer = node.id;
    obj->version = old->version + 1;
    obj->visible = old->visible;
    obj->model = out.model;
    if (old->block_visible.size() == obj->block_visible.size())
    {
        obj->block_visible = old->block_visible;
    }
    obj->color = old->color;
    if (obj->color.active())
    {
        if (find_fields(*obj->mesh, *obj->color.association, obj->color.field).empty())
        {
            obj->set_solid_coloring(false);
        }
        else
        {
            obj->color.range = data_range(*obj->mesh, obj->color);
        }
    }
    for (auto& slot : m_objects)
    {
        if (slot->id == obj->id)
        {
            slot = std::move(obj);
            break;
        }
    }
}

void Scene::apply_glyph_output(FilterNode& node, size_t port, OutputData& out)
{
    GlyphObject* g = find_glyphs(node.outputs[port]);
    if (!g)
    {
        auto created = std::make_unique<GlyphObject>();
        created->id = m_next_id++;
        created->producer = node.id;
        created->version = 0;
        node.outputs[port] = created->id;
        m_glyphs.push_back(std::move(created));
        g = m_glyphs.back().get();
    }
    else
    {
        m_ctx.release_later(std::move(g->gpu)); // (the old instance buffer may be in use)
    }
    g->name = output_name(node, port);
    g->data = std::move(out.glyphs);
    update_series_range(node, *g);
    g->origin = out.origin;
    g->model = out.model;
    g->gpu = std::make_unique<GpuGlyphs>(m_ctx, *g->data);
    if (!g->style.fixed_range)
    {
        g->style.range = g->auto_range();
    }
    ++g->version;
    if (time_series_playing())
    {
        viewer_log.debug("{}: {} glyphs (of {} anchors), |v| in [{:.4g}, {:.4g}]", g->name, g->data->size(),
                         g->data->candidates, g->data->min_magnitude, g->data->max_magnitude);
    }
    else
    {
        viewer_log.info("{}: {} glyphs (of {} anchors), |v| in [{:.4g}, {:.4g}]", g->name, g->data->size(),
                        g->data->candidates, g->data->min_magnitude, g->data->max_magnitude);
    }
}

void Scene::apply_outputs(FilterNode& node, std::vector<OutputData> outputs)
{
    for (size_t i = 0; i < outputs.size() && i < node.outputs.size(); ++i)
    {
        OutputData& out = outputs[i];
        if (out.kind == DataKind::Mesh && out.mesh)
        {
            apply_mesh_output(node, i, out);
        }
        else if (out.kind == DataKind::Glyphs && out.glyphs)
        {
            apply_glyph_output(node, i, out);
        }
    }
}

std::vector<GlyphDrawItem> Scene::glyph_draw_items(const View& view) const
{
    std::vector<GlyphDrawItem> items;
    for (const auto& g : m_glyphs)
    {
        if (!view.shows(g->id, g->visible) || !g->gpu || !g->data || g->gpu->count() == 0)
        {
            continue;
        }
        const GlyphStyle& s = g->style;
        // Automatic size: the longest glyph spans about one glyph spacing, so they don't overlap.
        float spacing = g->data->spacing;
        if (!(spacing > 0.0f))
        {
            spacing = 1.0f;
        }
        GlyphDrawItem item;
        item.glyphs = g->gpu.get();
        item.model = g->model.cast<double>();
        item.uniform_length = s.length == GlyphStyle::Length::Uniform;
        const float length = s.size * 0.9f * spacing;
        const float reference = s.reference > 0.0f ? s.reference : g->auto_reference();
        item.length_scale = item.uniform_length ? length : reference > 0.0f ? length / reference : 0.0f;
        item.shaft_radius = s.thickness * 0.05f * spacing;
        item.color_map = s.color_by_magnitude ? static_cast<int>(s.color_map) : -1;
        item.range_min = s.range.valid() ? float(s.range.min) : 0.0f;
        item.range_max = s.range.valid() ? float(s.range.max) : 1.0f;
        item.color = s.color;
        if (const FilterNode* producer = find_filter(g->producer); producer && !producer->inputs.empty())
        {
            item.object = producer->inputs.front();
        }
        items.push_back(item);
    }
    return items;
}

} // namespace mesh_tools::viewer

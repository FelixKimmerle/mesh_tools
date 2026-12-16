// Python bindings of mesh_viewer (nanobind): mesh_viewer._core, wrapped by the package
// mesh_viewer (src/python/mesh_viewer/__init__.py).
//
// A Figure is a scene (its own meshes on the GPU) with one view (camera + display settings),
// rendered offscreen into images: no window, no display needed. Meshes are mesh_io.Mesh objects
// (the type mesh_io binds, shared through nanobind) or files.
#include "app/application.hpp"
#include "app/cli.hpp"
#include "core/cell_geometry.hpp"
#include "log/log.hpp"
#include "offscreen/offscreen_renderer.hpp"
#include "pipeline/filters.hpp"
#include "platform/paths.hpp"
#include "render/color_map.hpp"
#include "render/png.hpp"
#include "scene/scene.hpp"
#include "vulkan/context.hpp"
#include "vulkan/loader.hpp"

#include <mesh.hpp>

#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/vector.h>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace nb = nanobind;
using namespace nb::literals;
using namespace mesh_tools;
using namespace mesh_tools::viewer;

namespace
{

// One GPU device and one offscreen renderer (one ImGui context) for the whole process. Never
// destroyed: Figures may outlive module teardown at interpreter exit, and their scenes need the
// device.
bool g_runtime_started = false; // the Vulkan device is chosen: set_device() comes too late

struct Runtime
{
    // With the window surface extensions when the driver has them (no display needed): images
    // offscreen, and Figure.show() can open a window on the same context and scenes.
    VulkanContext ctx{VulkanContext::available_surface_extensions()};
    OffscreenRenderer renderer{ctx};

    static Runtime& get()
    {
        g_runtime_started = true;
        static Runtime* runtime = new Runtime();
        return *runtime;
    }
};

std::string normalized(std::string s)
{
    std::string out;
    for (char c : s)
    {
        if (c != ' ' && c != '_' && c != '-')
        {
            out += char(std::tolower(static_cast<unsigned char>(c)));
        }
    }
    return out;
}

size_t parse_color_map(const std::string& name)
{
    const auto presets = color_map_presets();
    const std::string want = normalized(name) == "coolwarm" ? "cooltowarm" : normalized(name);
    for (size_t i = 0; i < presets.size(); ++i)
    {
        if (normalized(presets[i].name) == want)
        {
            return i;
        }
    }
    std::string names;
    for (const auto& p : presets)
    {
        names += (names.empty() ? "" : ", ") + p.name;
    }
    throw std::invalid_argument("unknown color map '" + name + "' (" + names + ")");
}

int parse_component(const nb::object& c)
{
    if (nb::isinstance<nb::int_>(c))
    {
        return nb::cast<int>(c);
    }
    const std::string s = normalized(nb::cast<std::string>(c));
    if (s == "magnitude" || s == "mag")
    {
        return proc::magnitude_component;
    }
    if (s.size() == 1 && s[0] >= 'x' && s[0] <= 'z')
    {
        return s[0] - 'x';
    }
    throw std::invalid_argument("component: an index, 'x', 'y', 'z' or 'magnitude'");
}

ComplexPart parse_part(const std::string& part)
{
    const std::string s = normalized(part);
    if (s == "real" || s == "re")
    {
        return ComplexPart::Real;
    }
    if (s == "imag" || s == "imaginary" || s == "im")
    {
        return ComplexPart::Imaginary;
    }
    if (s == "magnitude" || s == "abs")
    {
        return ComplexPart::Magnitude;
    }
    if (s == "phase" || s == "arg")
    {
        return ComplexPart::Phase;
    }
    throw std::invalid_argument("part: 'real', 'imag', 'magnitude' or 'phase'");
}

std::optional<ViewPreset> parse_view(const std::string& view)
{
    const std::string s = normalized(view);
    if (s == "iso" || s == "isometric")
    {
        return ViewPreset::Isometric;
    }
    const std::pair<const char*, ViewPreset> presets[] = {{"+x", ViewPreset::PosX}, {"x", ViewPreset::PosX},
                                                          {"-x", ViewPreset::NegX}, {"+y", ViewPreset::PosY},
                                                          {"y", ViewPreset::PosY},  {"-y", ViewPreset::NegY},
                                                          {"+z", ViewPreset::PosZ}, {"z", ViewPreset::PosZ},
                                                          {"-z", ViewPreset::NegZ}};
    for (const auto& [name, preset] : presets)
    {
        if (s == name)
        {
            return preset;
        }
    }
    throw std::invalid_argument("view: 'iso', '+x', '-x', '+y', '-y', '+z' or '-z' (looking along that axis)");
}

Eigen::Vector3f vec3(const std::array<double, 3>& v)
{
    return Eigen::Vector3f(float(v[0]), float(v[1]), float(v[2]));
}

class Figure;

// Cells of one object, for Figure.camera(focus=...) and Figure.highlight().
struct Cells
{
    const Scene* scene = nullptr; // of the figure the cells belong to
    std::vector<SelectionItem> items;
};

void apply_python_color(ColorBy& target, SceneObject& o, const std::optional<std::string>& field,
                        const nb::object& component, const std::optional<std::string>& part,
                        const std::optional<std::string>& cmap, const std::optional<std::pair<double, double>>& range,
                        std::optional<bool> legend, bool blocks)
{
    if (!field)
    {
        apply_solid_coloring(target, blocks);
    }
    else
    {
        const proc::Mesh64& mesh = *o.mesh;
        std::optional<FieldAssociation> association;
        if (mesh.point_data.count(*field))
        {
            association = FieldAssociation::Point;
        }
        else if (!find_fields(mesh, FieldAssociation::Cell, *field).empty())
        {
            association = FieldAssociation::Cell;
        }
        if (!association)
        {
            throw std::invalid_argument("no point or cell data '" + *field + "' on " + o.name);
        }
        apply_color_by(target, mesh, association, *field,
                       component.is_none() ? proc::magnitude_component : parse_component(component), o.version,
                       o.time_series && o.time_series->harmonic);
        if (part)
        {
            apply_complex_part(target, mesh, parse_part(*part)); // phase: cyclic color map, range [-pi, pi]
        }
    }
    if (cmap)
    {
        target.color_map = parse_color_map(*cmap);
    }
    if (range)
    {
        target.range = {};
        target.range.add(range->first);
        target.range.add(range->second);
        if (o.time_series)
        {
            o.time_series->lock_color_range = true; // keep it over the time steps
        }
    }
    if (legend)
    {
        target.show_legend = *legend;
    }
}

// A mesh in a Figure (a handle: the Figure owns the data).
class MeshObject
{
  public:
    MeshObject(std::shared_ptr<Scene> scene, ObjectId id) : m_scene(std::move(scene)), m_id(id)
    {
    }

    SceneObject& obj() const
    {
        SceneObject* o = m_scene->find(m_id);
        if (!o)
        {
            throw std::runtime_error("the object was removed from its figure");
        }
        return *o;
    }
    ObjectId id() const
    {
        return m_id;
    }
    const Scene* scene() const
    {
        return m_scene.get();
    }

    void color(const std::optional<std::string>& field, const nb::object& component, const std::optional<std::string>& part,
               const std::optional<std::string>& cmap, const std::optional<std::pair<double, double>>& range,
               std::optional<bool> legend, bool blocks)
    {
        SceneObject& o = obj();
        apply_python_color(o.color, o, field, component, part, cmap, range, legend, blocks);
    }

    Cells cells(const std::vector<uint64_t>& ids, uint32_t block) const
    {
        const SceneObject& o = obj();
        if (block >= o.mesh->cell_blocks.size())
        {
            throw std::out_of_range("block " + std::to_string(block) + " of " + o.name + " does not exist");
        }
        const size_t n = proc::num_cells(o.mesh->cell_blocks[block]);
        Cells c{m_scene.get(), {}};
        for (uint64_t id : ids)
        {
            if (id >= n)
            {
                throw std::out_of_range("cell " + std::to_string(id) + " of block " + std::to_string(block) + " of " +
                                        o.name + " does not exist (" + std::to_string(n) + " cells)");
            }
            c.items.push_back(SelectionItem::make_cell(m_id, block, id));
        }
        return c;
    }

    Cells blocks(const std::vector<uint32_t>& ids) const
    {
        const SceneObject& o = obj();
        Cells c{m_scene.get(), {}};
        for (uint32_t b : ids)
        {
            if (b >= o.mesh->cell_blocks.size())
            {
                throw std::out_of_range("block " + std::to_string(b) + " of " + o.name + " does not exist");
            }
            c.items.push_back(SelectionItem::make_block(m_id, b));
        }
        return c;
    }

    size_t num_steps() const
    {
        const SceneObject& o = obj();
        return o.time_series ? o.time_series->num_steps() : 1;
    }
    std::vector<double> times() const
    {
        const SceneObject& o = obj();
        return o.time_series ? o.time_series->times : std::vector<double>{};
    }
    size_t step() const
    {
        const SceneObject& o = obj();
        return o.time_series ? o.time_series->current_step : 0;
    }
    void set_step(size_t step)
    {
        SceneObject& o = obj();
        if (!o.time_series || step >= o.time_series->num_steps())
        {
            throw std::out_of_range("step " + std::to_string(step) + " of " + o.name + " (" +
                                    std::to_string(num_steps()) + " steps)");
        }
        m_scene->set_time_step(m_id, step);
    }

    void harmonic(int steps_per_period)
    {
        if (!m_scene->animate_harmonic(m_id, steps_per_period))
        {
            throw std::runtime_error(obj().name + ": no complex fields to play (or already a time series)");
        }
        m_scene->timeline().playing = false; // images show one step
        obj().time_series->playing = false;
    }

  private:
    std::shared_ptr<Scene> m_scene;
    ObjectId m_id;
};

// Arrows of a vector array of a mesh in a Figure (the output of a Glyphs filter on it; made again
// when the mesh changes, e.g. another time step).
class GlyphsObject
{
  public:
    GlyphsObject(std::shared_ptr<Scene> scene, ObjectId filter) : m_scene(std::move(scene)), m_filter(filter)
    {
    }

    GlyphObject& glyphs() const
    {
        const FilterNode* node = m_scene->find_filter(m_filter);
        GlyphObject* g = node && !node->outputs.empty() ? m_scene->find_glyphs(node->outputs[0]) : nullptr;
        if (!g)
        {
            throw std::runtime_error("the glyphs were removed from their figure");
        }
        return *g;
    }
    ObjectId id() const
    {
        return glyphs().id;
    }

    void style(std::optional<float> size, const std::optional<std::string>& length, std::optional<float> thickness,
               const std::optional<std::array<float, 4>>& color, const std::optional<std::string>& cmap,
               const std::optional<std::pair<double, double>>& range, std::optional<float> reference,
               std::optional<bool> legend, std::optional<bool> same_scale)
    {
        GlyphObject& g = glyphs();
        GlyphStyle& s = g.style;
        if (legend)
        {
            s.show_legend = *legend;
        }
        if (same_scale)
        {
            s.series_scale = *same_scale;
            if (!s.fixed_range)
            {
                s.range = g.auto_range();
            }
        }
        if (reference)
        {
            if (*reference < 0.0f)
            {
                throw std::invalid_argument("reference: a magnitude > 0 (0: the longest arrow)");
            }
            s.reference = *reference;
        }
        if (size)
        {
            if (*size <= 0.0f)
            {
                throw std::invalid_argument("scale must be positive");
            }
            s.size = *size;
        }
        if (length)
        {
            const std::string l = normalized(*length);
            if (l == "magnitude")
            {
                s.length = GlyphStyle::Length::Magnitude;
            }
            else if (l == "uniform")
            {
                s.length = GlyphStyle::Length::Uniform;
            }
            else
            {
                throw std::invalid_argument("length: 'magnitude' (proportional to |v|) or 'uniform'");
            }
        }
        if (thickness)
        {
            if (*thickness <= 0.0f)
            {
                throw std::invalid_argument("thickness must be positive");
            }
            s.thickness = *thickness;
        }
        if (color)
        {
            s.color = *color;
            s.color_by_magnitude = false;
        }
        if (cmap)
        {
            s.color_map = parse_color_map(*cmap);
            s.color_by_magnitude = true;
        }
        if (range)
        {
            s.range = {};
            s.range.add(range->first);
            s.range.add(range->second);
            s.fixed_range = true;
        }
    }

    // The magnitude drawn one glyph spacing long (scale 1): the fixed reference, else the longest.
    float reference() const
    {
        const GlyphObject& g = glyphs();
        return g.style.reference > 0.0f ? g.style.reference : g.auto_reference();
    }

    size_t count() const
    {
        const GlyphObject& g = glyphs();
        return g.data ? g.data->size() : 0;
    }
    std::pair<double, double> magnitude_range() const
    {
        const GlyphObject& g = glyphs();
        return g.data ? std::pair{double(g.data->min_magnitude), double(g.data->max_magnitude)}
                      : std::pair{0.0, 0.0};
    }
    const Scene* scene() const
    {
        return m_scene.get();
    }

  private:
    std::shared_ptr<Scene> m_scene;
    ObjectId m_filter;
};

// Marked nodes, edges or cells of a mesh in a Figure (a MarkSet).
class MarksObject
{
  public:
    MarksObject(std::shared_ptr<Scene> scene, ObjectId id) : m_scene(std::move(scene)), m_id(id)
    {
    }
    MarkSet& set() const
    {
        MarkSet* m = m_scene->find_marks(m_id);
        if (!m)
        {
            throw std::runtime_error("the marks were removed from their figure");
        }
        return *m;
    }
    ObjectId id() const
    {
        return m_id;
    }
    const Scene* scene() const
    {
        return m_scene.get();
    }

  private:
    std::shared_ptr<Scene> m_scene;
    ObjectId m_id;
};

// How the camera is set up: applied at render time, when the scene (and its bounds) is final.
struct CameraSpec
{
    std::optional<ViewPreset> preset = ViewPreset::Isometric;
    std::optional<Eigen::Vector3f> direction;
    std::optional<Eigen::Vector3f> up;
    std::vector<SelectionItem> focus;
    float zoom = 1.0f;
    bool from_window = false; // the camera is where show()'s window left it: keep it
};

// One view of a Figure: shared with the window of show() (View) and how Python set it up.
struct FigureView
{
    std::shared_ptr<View> view = std::make_shared<View>();
    CameraSpec camera;
};

// Meshes, cells or blocks of the figure with `scene` (for focus, highlight, visibility).
std::vector<SelectionItem> items_of(const nb::object& what, const Scene* scene)
{
    std::vector<SelectionItem> items;
    auto add_one = [&](const nb::handle& h) {
        const Scene* owner = nullptr;
        if (nb::isinstance<MeshObject>(h))
        {
            const MeshObject& o = nb::cast<const MeshObject&>(h);
            owner = o.scene();
            items.push_back(SelectionItem::make_object(o.id()));
        }
        else if (nb::isinstance<GlyphsObject>(h))
        {
            const GlyphsObject& g = nb::cast<const GlyphsObject&>(h);
            owner = g.scene();
            items.push_back(SelectionItem::make_object(g.id()));
        }
        else if (nb::isinstance<MarksObject>(h))
        {
            const MarksObject& mk = nb::cast<const MarksObject&>(h);
            owner = mk.scene();
            items.push_back(SelectionItem::make_object(mk.id()));
        }
        else if (nb::isinstance<Cells>(h))
        {
            const Cells& c = nb::cast<const Cells&>(h);
            owner = c.scene;
            items.insert(items.end(), c.items.begin(), c.items.end());
        }
        else
        {
            throw std::invalid_argument("expected a mesh of this figure or its cells / blocks");
        }
        if (owner != scene)
        {
            throw std::invalid_argument("the mesh does not belong to this figure");
        }
    };
    if (nb::isinstance<nb::list>(what) || nb::isinstance<nb::tuple>(what))
    {
        for (nb::handle h : what)
        {
            add_one(h);
        }
    }
    else
    {
        add_one(what);
    }
    return items;
}

// Tight frustum fit over all visible meshes/glyphs in `view`, keeping the current camera orientation.
bool frame_view_tight(const Scene& scene, const View& view, const Eigen::Vector3f& center, Camera& c)
{
    auto fitter = c.make_frustum_fitter(center, 1.08f);
    bool any = false;
    for (const auto& obj : scene.objects())
    {
        if (!obj->mesh || !view.shows(obj->id, obj->visible))
        {
            continue;
        }
        const auto& pts = obj->mesh->points;
        const Eigen::Vector3d origin = obj->origin;
        const Eigen::Matrix4f& M = obj->model;
        for (size_t i = 0; i + 2 < pts.size(); i += 3)
        {
            const Eigen::Vector4f local(float(pts[i] - origin.x()), float(pts[i + 1] - origin.y()),
                                        float(pts[i + 2] - origin.z()), 1.0f);
            fitter.include((M * local).head<3>());
            any = true;
        }
    }
    for (const auto& g : scene.glyph_objects())
    {
        if (!g->data || !view.shows(g->id, g->visible))
        {
            continue;
        }
        const auto& pos = g->data->positions;
        const Eigen::Matrix4f& M = g->model;
        for (size_t i = 0; i + 2 < pos.size(); i += 3)
        {
            fitter.include((M * Eigen::Vector4f(pos[i], pos[i + 1], pos[i + 2], 1.0f)).head<3>());
            any = true;
        }
    }
    if (!any || !(fitter.max_dist > 0.0f))
    {
        return false;
    }
    c.frame_distance(center, fitter.max_dist, false);
    return true;
}

// Orientation first (keeps target / distance), then framing (keeps the orientation).
void apply_camera(const Scene& scene, FigureView& fv, float tile_aspect = 0.0f)
{
    Camera& c = fv.view->camera;
    if (tile_aspect > 0.0f)
    {
        c.aspect = tile_aspect;
    }
    const auto bounds = scene.bounds_or_all(fv.view.get());
    if (bounds)
    {
        c.set_scene_bounds(bounds->first, bounds->second);
    }
    const CameraSpec& spec = fv.camera;
    if (spec.from_window)
    {
        return;
    }
    if (spec.preset)
    {
        c.set_view(*spec.preset, false);
    }
    if (spec.direction)
    {
        Eigen::Vector3f up = spec.up.value_or(Eigen::Vector3f::UnitZ());
        if (std::abs(spec.direction->normalized().dot(up.normalized())) > 0.999f)
        {
            up = Eigen::Vector3f::UnitY(); // looking along the up axis
        }
        c.look_along(*spec.direction, up, false);
    }
    else if (spec.up && spec.preset)
    {
        c.look_along(c.forward(), *spec.up, false);
    }
    Selection focus;
    focus.items = spec.focus;
    if (const auto b = scene.selection_bounds(focus); b && !focus.empty())
    {
        c.frame(b->first, b->second, false);
    }
    else if (bounds)
    {
        if (!frame_view_tight(scene, *fv.view, bounds->first, c))
        {
            c.frame(bounds->first, bounds->second, false); // fallback when view has no mesh vertices
        }
    }
    c.distance /= spec.zoom;
}

// A view of a Figure, for Python (fig[1]): its camera, display settings and which meshes it shows.
class ViewRef
{
  public:
    ViewRef(std::shared_ptr<Scene> scene, std::shared_ptr<FigureView> view)
        : m_scene(std::move(scene)), m_view(std::move(view))
    {
    }

    RenderSettings& settings()
    {
        return m_view->view->settings;
    }

    void camera(const std::optional<std::string>& view, const std::optional<std::array<double, 3>>& direction,
                const std::optional<std::array<double, 3>>& up, const nb::object& focus, std::optional<double> zoom)
    {
        CameraSpec& spec = m_view->camera;
        spec.from_window = false; // set up from here again
        if (view)
        {
            spec.preset = parse_view(*view);
            spec.direction.reset();
        }
        if (direction)
        {
            spec.direction = vec3(*direction);
            spec.preset.reset();
        }
        if (up)
        {
            spec.up = vec3(*up);
        }
        if (!focus.is_none())
        {
            spec.focus = items_of(focus, m_scene.get());
        }
        if (zoom)
        {
            if (*zoom <= 0.0)
            {
                throw std::invalid_argument("zoom must be positive");
            }
            spec.zoom = float(*zoom);
        }
    }

    nb::dict camera_state()
    {
        {
            nb::gil_scoped_release release;
            settle(*m_scene, settings());
            apply_camera(*m_scene, *m_view);
        }
        const Camera& c = m_view->view->camera;
        nb::dict d;
        auto list = [](const Eigen::Vector3f& v) { return std::array<double, 3>{v.x(), v.y(), v.z()}; };
        d["position"] = list(c.position());
        d["target"] = list(c.target);
        d["up"] = list(c.up());
        d["distance"] = double(c.distance);
        return d;
    }

    // Shows / hides meshes in this view (they stay as they are in the figure's other views).
    void set_shown(const nb::object& what, bool show)
    {
        for (const SelectionItem& item : items_of(what, m_scene.get()))
        {
            if (item.kind != SelectionItem::Kind::Object)
            {
                throw std::invalid_argument("show / hide whole meshes (blocks: MeshObject.blocks_visible)");
            }
            if (show)
            {
                m_view->view->hidden.erase(item.object);
                if (SceneObject* o = m_scene->find(item.object))
                {
                    o->visible = true;
                }
                else if (GlyphObject* g = m_scene->find_glyphs(item.object))
                {
                    g->visible = true;
                }
                else if (MarkSet* mk = m_scene->find_marks(item.object))
                {
                    mk->visible = true;
                }
            }
            else
            {
                m_view->view->hidden.insert(item.object);
            }
        }
    }
    bool shows(const nb::object& what) const
    {
        if (nb::isinstance<GlyphsObject>(what))
        {
            const GlyphsObject& g = nb::cast<const GlyphsObject&>(what);
            return m_view->view->shows(g.id(), g.glyphs().visible);
        }
        if (nb::isinstance<MarksObject>(what))
        {
            const MarksObject& mk = nb::cast<const MarksObject&>(what);
            return m_view->view->shows(mk.id(), mk.set().visible);
        }
        const MeshObject& obj = nb::cast<const MeshObject&>(what);
        return m_view->view->shows(obj.id(), obj.obj().visible);
    }

    bool linked() const
    {
        return m_view->view->camera_linked;
    }
    void set_linked(bool v)
    {
        m_view->view->camera_linked = v;
    }

    void color(const MeshObject& mesh, const std::optional<std::string>& field, const nb::object& component,
               const std::optional<std::string>& part, const std::optional<std::string>& cmap,
               const std::optional<std::pair<double, double>>& range, std::optional<bool> legend, bool blocks)
    {
        if (mesh.scene() != m_scene.get())
        {
            throw std::invalid_argument("the mesh belongs to a different figure");
        }
        SceneObject& o = mesh.obj();
        ColorBy& target = m_view->view->edit_color(o.id, o.color);
        apply_python_color(target, o, field, component, part, cmap, range, legend, blocks);
    }

  private:
    std::shared_ptr<Scene> m_scene;
    std::shared_ptr<FigureView> m_view;
};

class Figure
{
  public:
    Figure(uint32_t width, uint32_t height, int rows, int columns)
        : m_width(width), m_height(height), m_columns(columns)
    {
        if (width == 0 || height == 0)
        {
            throw std::invalid_argument("width and height must be positive");
        }
        if (rows < 1 || columns < 1)
        {
            throw std::invalid_argument("shape: at least one row and one column of views");
        }
        m_scene = std::make_shared<Scene>(Runtime::get().ctx);
        // Images only, until show() opens a window: no ray tracing BVH, no exploded view geometry
        // ahead of time (show() builds what picking needs before the window opens).
        m_scene->set_interactive(false);
        for (int i = 0; i < rows * columns; ++i)
        {
            m_views.push_back(std::make_shared<FigureView>());
        }
    }

    // `views`: indices of the views that show it (None: all).
    MeshObject add(const nb::object& data, const std::optional<std::string>& name,
                   const std::optional<std::vector<int>>& views)
    {
        if (views)
        {
            for (int v : *views)
            {
                if (v < 0 || size_t(v) >= m_views.size())
                {
                    throw std::out_of_range("view " + std::to_string(v) + " (the figure has " +
                                            std::to_string(m_views.size()) + ")");
                }
            }
        }
        SceneObject* obj = nullptr;
        if (nb::isinstance<nb::str>(data) || nb::hasattr(data, "__fspath__"))
        {
            const std::filesystem::path path(nb::cast<std::string>(nb::module_::import_("os").attr("fspath")(data)));
            nb::gil_scoped_release release;
            obj = &m_scene->load_file(path);
        }
        else
        {
            const DynamicMesh& mesh = nb::cast<const DynamicMesh&>(data);
            proc::Mesh64 m64 = mesh.cast<int64_t, double>();
            const std::string n = name ? *name : "mesh " + std::to_string(++m_unnamed);
            nb::gil_scoped_release release;
            obj = &m_scene->add_mesh(n, std::move(m64));
        }
        if (name)
        {
            obj->name = *name;
        }
        if (views)
        {
            for (size_t v = 0; v < m_views.size(); ++v)
            {
                if (std::find(views->begin(), views->end(), int(v)) == views->end())
                {
                    m_views[v]->view->hidden.insert(obj->id);
                }
            }
        }
        return MeshObject(m_scene, obj->id);
    }

    // Arrows for a vector array of `mesh` (a Glyphs filter on it); `views`: the views that show
    // them (None: those that show the mesh).
    GlyphsObject add_glyphs(const MeshObject& mesh, const std::optional<std::string>& field, double phase,
                            const std::string& thinning, int max_glyphs, int stride, bool surface_only,
                            const std::optional<std::vector<int>>& views)
    {
        if (mesh.scene() != m_scene.get())
        {
            throw std::invalid_argument("the mesh does not belong to this figure");
        }
        const SceneObject& obj = mesh.obj();
        GlyphParameters p;
        if (field)
        {
            const FieldInfo* f = obj.info.find_field(true, *field);
            p.location = proc::FieldLocation::Point;
            if (!f)
            {
                f = obj.info.find_field(false, *field);
                p.location = proc::FieldLocation::Cell;
            }
            if (!f)
            {
                throw std::invalid_argument("no point or cell data '" + *field + "' on " + obj.name);
            }
            if (f->components != 2 && f->components != 3)
            {
                throw std::invalid_argument("'" + *field + "' is not a vector array (" +
                                            std::to_string(f->components) + " components; 2 or 3 needed)");
            }
            p.field = *field;
        }
        const std::string t = normalized(thinning);
        p.thinning = t == "even"     ? proc::GlyphThinning::Even
                     : t == "stride" ? proc::GlyphThinning::Stride
                     : t == "all"    ? proc::GlyphThinning::None
                                     : throw std::invalid_argument("thinning: 'even', 'stride' or 'all'");
        p.phase = phase;
        p.max_glyphs = std::max(max_glyphs, 1);
        p.stride = std::max(stride, 1);
        p.surface_only = surface_only;

        const ObjectId id = m_scene->add_filter("Glyphs", mesh.id());
        FilterNode* node = m_scene->find_filter(id);
        if (!node)
        {
            throw std::runtime_error("could not add the Glyphs filter");
        }
        if (!field)
        {
            const double chosen_phase = p.phase;
            p.field = glyph_parameters(*node->filter)->field; // the first vector array
            p.phase = chosen_phase;
            p.location = glyph_parameters(*node->filter)->location;
            if (p.field.empty())
            {
                m_scene->remove(id);
                throw std::invalid_argument(obj.name + " has no vector arrays (2 or 3 components)");
            }
        }
        set_glyph_parameters(*node->filter, p);
        ++node->params_version;
        {
            nb::gil_scoped_release release;
            prepare_views(); // runs the filter: the glyph set exists afterwards
        }
        node = m_scene->find_filter(id);
        if (!node->error.empty() || node->outputs.empty() || !m_scene->find_glyphs(node->outputs[0]))
        {
            const std::string error = node->error.empty() ? std::string("no glyphs") : node->error;
            m_scene->remove(id);
            throw std::runtime_error("glyphs of " + obj.name + ": " + error);
        }
        const ObjectId glyphs = node->outputs[0];
        for (size_t v = 0; v < m_views.size(); ++v)
        {
            View& view = *m_views[v]->view;
            const bool wanted = views ? std::find(views->begin(), views->end(), int(v)) != views->end()
                                      : !view.hidden.contains(mesh.id());
            if (!wanted)
            {
                view.hidden.insert(glyphs);
            }
        }
        return GlyphsObject(m_scene, id);
    }

    // The shared timeline of the figure's time series (all of them, matched by time).
    std::vector<double> times()
    {
        m_scene->sync_timeline();
        return m_scene->timeline().times;
    }
    double time()
    {
        m_scene->sync_timeline();
        return m_scene->timeline().current_time();
    }
    // Moves every time series to its last step at or before `t`.
    void set_time(double t)
    {
        m_scene->sync_timeline();
        const Timeline& timeline = m_scene->timeline();
        if (timeline.times.empty())
        {
            throw std::runtime_error("the figure has no time series");
        }
        nb::gil_scoped_release release;
        m_scene->set_timeline_step(timeline.step_at(t));
    }

    // Marks nodes, edges (node pairs) or cells (of `block`) of `mesh`; `views`: the views that show
    // them (None: those that show the mesh).
    MarksObject mark(const MeshObject& mesh, const std::string& kind, const std::vector<uint64_t>& ids,
                     const std::vector<std::array<uint64_t, 2>>& edges,
                     const std::vector<std::vector<uint64_t>>& faces, uint32_t block,
                     const std::array<float, 4>& color, const std::string& label, float size,
                     const std::optional<std::vector<int>>& views)
    {
        if (mesh.scene() != m_scene.get())
        {
            throw std::invalid_argument("the mesh does not belong to this figure");
        }
        MarkSet set;
        set.color = color;
        set.label = label;
        set.size = size;
        if (kind == "nodes")
        {
            set.kind = MarkSet::Kind::Nodes;
            set.nodes = ids;
        }
        else if (kind == "edges")
        {
            set.kind = MarkSet::Kind::Edges;
            set.edges = edges;
        }
        else if (kind == "faces")
        {
            set.kind = MarkSet::Kind::Faces;
            set.faces = faces;
        }
        else
        {
            set.kind = MarkSet::Kind::Cells;
            for (uint64_t c : ids)
            {
                set.cells.push_back({block, c});
            }
        }
        const ObjectId id = m_scene->add_marks(mesh.id(), std::move(set)).id;
        for (size_t v = 0; v < m_views.size(); ++v)
        {
            View& view = *m_views[v]->view;
            const bool wanted = views ? std::find(views->begin(), views->end(), int(v)) != views->end()
                                      : !view.hidden.contains(mesh.id());
            if (!wanted)
            {
                view.hidden.insert(id);
            }
        }
        return MarksObject(m_scene, id);
    }

    ViewRef view(int i)
    {
        if (i < 0 || size_t(i) >= m_views.size())
        {
            throw std::out_of_range("view " + std::to_string(i) + " (the figure has " +
                                    std::to_string(m_views.size()) + ")");
        }
        return ViewRef(m_scene, m_views[size_t(i)]);
    }
    size_t num_views() const
    {
        return m_views.size();
    }
    std::pair<int, int> shape() const
    {
        return {int(m_views.size()) / m_columns, m_columns};
    }

    void highlight(const nb::object& what)
    {
        for (const SelectionItem& item : items_of(what, m_scene.get()))
        {
            if (!m_selection.contains(item))
            {
                m_selection.items.push_back(item);
            }
        }
    }
    void clear_highlight()
    {
        m_selection.clear();
    }

    RgbaImage render(std::optional<uint32_t> width, std::optional<uint32_t> height)
    {
        const uint32_t w = width.value_or(m_width), h = height.value_or(m_height);
        if (w == 0 || h == 0)
        {
            throw std::invalid_argument("width and height must be positive");
        }
        nb::gil_scoped_release release;
        prepare_views();
        std::vector<View*> views;
        for (const auto& fv : m_views)
        {
            views.push_back(fv->view.get());
        }
        return Runtime::get().renderer.render(*m_scene, views, m_columns, m_selection, w, h, title);
    }

    // A window on this figure (its views side by side; reduced UI, a button switches to the full
    // app); blocks until it is closed. Cameras, visibility, selection and display settings
    // changed there stay in the figure.
    // `screenshot` (tests): save the window's 3D view as PNG once everything is drawn, then close.
    void show(const std::string& screenshot = {}, bool full = false, bool play = false,
              std::optional<float> fps = std::nullopt, bool screenshot_window = false)
    {
        Runtime& runtime = Runtime::get();
        if (!runtime.ctx.swapchain_support())
        {
            throw std::runtime_error(
                "this Vulkan driver cannot open windows (no window surface extensions); use images");
        }
        ApplicationConfig config;
        config.window.title = title.empty() ? std::string("mesh_viewer") : title;
        config.window.width = int(std::max<uint32_t>(m_width, 960));
        config.window.height = int(std::max<uint32_t>(m_height, 640));
        config.startup_sphere = false;
        config.log_file = false;
        config.reduced_ui = !full;
        config.screenshot = screenshot;
        config.screenshot_window = screenshot_window;
        m_scene->sync_timeline();
        if (fps)
        {
            m_scene->timeline().fps = std::max(*fps, 0.1f);
        }
        m_scene->timeline().playing = play && m_scene->timeline().num_steps() > 1;
        const logging::Level prev_level = logging::Logger::instance().min_level();
        if (prev_level > logging::Level::Info)
        {
            logging::Logger::instance().set_min_level(logging::Level::Info);
        }
        try
        {
            nb::gil_scoped_release release;
            prepare_views();
            std::vector<std::shared_ptr<View>> views;
            for (const auto& fv : m_views)
            {
                views.push_back(fv->view);
            }
            {
                Application app(config, ExternalSession{runtime.ctx, m_scene, views, m_selection});
                app.run(); // the window made the scene interactive (picking, exploded view ready)
            }
            m_scene->set_interactive(false); // images again: what is added from now on is render-only
        }
        catch (...)
        {
            logging::Logger::instance().set_min_level(prev_level);
            throw;
        }
        logging::Logger::instance().set_min_level(prev_level);
        m_scene->timeline().playing = false; // images show one step
        for (const auto& fv : m_views)
        {
            fv->camera.from_window = true; // keep where the user left the cameras
        }
    }

    uint32_t m_width, m_height;
    std::string title; // drawn centered above the views

  private:
    void prepare_views()
    {
        std::vector<const View*> views;
        views.reserve(m_views.size());
        for (const auto& fv : m_views)
        {
            views.push_back(fv->view.get());
        }
        RenderSettings merged = merge_view_settings(views);
        for (const auto& fv : m_views)
        {
            const RenderSettings& s = fv->view->settings;
            merged.explode.value = std::max(merged.explode.value, s.explode.enabled ? s.explode.gap : 0.0f);
        }
        settle(*m_scene, merged);
        const int cols = std::max(1, m_columns);
        const int rows = std::max(1, int((m_views.size() + size_t(cols) - 1) / size_t(cols)));
        const float tile_aspect = (float(m_width) / float(cols)) / std::max(1.0f, float(m_height) / float(rows));
        for (const auto& fv : m_views)
        {
            apply_camera(*m_scene, *fv, tile_aspect);
        }
    }

    std::shared_ptr<Scene> m_scene;
    std::vector<std::shared_ptr<FigureView>> m_views; // row by row
    int m_columns = 1;
    Selection m_selection;
    int m_unnamed = 0;
};

nb::ndarray<nb::numpy, uint8_t> to_numpy(RgbaImage&& img)
{
    auto* data = new std::vector<uint8_t>(std::move(img.rgba));
    nb::capsule owner(data, [](void* p) noexcept { delete static_cast<std::vector<uint8_t>*>(p); });
    return nb::ndarray<nb::numpy, uint8_t>(data->data(), {size_t(img.height), size_t(img.width), size_t(4)}, owner);
}

void bind_free_functions(nb::module_& m)
{
    m.def(
        "_devices",
        [] {
            std::vector<nb::dict> out;
            for (const auto& d : list_vulkan_devices())
            {
                nb::dict e;
                e["index"] = d.index;
                e["name"] = d.name;
                e["type"] = d.type;
                e["vulkan"] = std::to_string(VK_API_VERSION_MAJOR(d.api_version)) + "." +
                              std::to_string(VK_API_VERSION_MINOR(d.api_version));
                e["can_draw"] = d.graphics;
                out.push_back(e);
            }
            return out;
        },
        "The Vulkan devices (see mesh_viewer.devices()).");
    m.def(
        "_set_device",
        [](const std::string& device) {
            if (g_runtime_started)
            {
                throw std::runtime_error("set_device() before the first image or window: the device is chosen then");
            }
            set_preferred_vulkan_device(device);
        },
        "device"_a, "See mesh_viewer.set_device().");
    m.def("_vulkan_install_hint", &vulkan_install_hint);
    m.def("_set_data_dir", [](const std::string& dir) { set_data_dir(dir); }, "dir"_a,
          "Where the package's shaders/ and res/ are (called by mesh_viewer/__init__.py).");
    m.def(
        "_run_cli",
        [](const std::vector<std::string>& args) {
            std::vector<const char*> argv;
            for (const std::string& a : args)
            {
                argv.push_back(a.c_str());
            }
            argv.push_back(nullptr);
            // The app's own log level (the module defaults to warnings for notebooks).
            const logging::Level before = logging::Logger::instance().min_level();
            logging::Logger::instance().set_min_level(logging::Level::Info);
            int code = 0;
            {
                nb::gil_scoped_release release;
                code = run_cli(int(args.size()), argv.data());
            }
            logging::Logger::instance().set_min_level(before);
            return code;
        },
        "argv"_a, "The mesh_viewer app with these command line arguments (argv[0]: the program name); blocks.");
    m.def(
        "set_log_level",
        [](const std::string& level) {
            const std::string s = normalized(level);
            const logging::Level l = s == "debug"     ? logging::Level::Debug
                                     : s == "info"    ? logging::Level::Info
                                     : s == "warning" ? logging::Level::Warning
                                     : s == "error"   ? logging::Level::Error
                                                      : throw std::invalid_argument("level: debug, info, warning, error");
            logging::Logger::instance().set_min_level(l);
        },
        "level"_a, "Messages of the viewer on stderr from this level on: 'debug', 'info', 'warning' (default), 'error'.");
    m.def(
        "color_maps",
        [] {
            std::vector<std::string> names;
            for (const auto& p : color_map_presets())
            {
                names.push_back(p.name);
            }
            return names;
        },
        "Names of the built-in color maps.");
    m.def(
        "encode_png",
        [](nb::ndarray<const uint8_t, nb::ndim<3>, nb::c_contig, nb::device::cpu> img) {
            if (img.shape(2) != 4)
            {
                throw std::invalid_argument("an (h, w, 4) uint8 RGBA image");
            }
            const std::vector<uint8_t> png =
                encode_png(uint32_t(img.shape(1)), uint32_t(img.shape(0)),
                           std::span<const uint8_t>(img.data(), img.size()));
            return nb::bytes(reinterpret_cast<const char*>(png.data()), png.size());
        },
        "image"_a, "PNG file contents of an (h, w, 4) uint8 RGBA image.");
}

void bind_scene_handles(nb::module_& m)
{
    nb::class_<Cells>(m, "Cells", "Cells or cell blocks of one mesh (for focus and highlight).")
        .def_prop_ro(
            "count", [](const Cells& c) { return c.items.size(); }, "The number of cells / blocks.")
        .def("__len__", [](const Cells& c) { return c.items.size(); });

    nb::class_<MeshObject>(m, "MeshObject", "A mesh shown in a Figure.")
        .def_prop_rw(
            "name", [](const MeshObject& o) { return o.obj().name; },
            [](MeshObject& o, const std::string& n) { o.obj().name = n; }, "The name shown in legends and the window.")
        .def_prop_rw(
            "visible", [](const MeshObject& o) { return o.obj().visible; },
            [](MeshObject& o, bool v) { o.obj().visible = v; }, "Whether the mesh is drawn (in all views).")
        .def_prop_rw(
            "blocks_visible",
            [](const MeshObject& o) {
                std::vector<bool> v;
                for (uint8_t b : o.obj().block_visible)
                {
                    v.push_back(b != 0);
                }
                return v;
            },
            [](MeshObject& o, const std::vector<bool>& v) {
                auto& flags = o.obj().block_visible;
                if (v.size() != flags.size())
                {
                    throw std::invalid_argument("one flag per cell block (" + std::to_string(flags.size()) + ")");
                }
                for (size_t i = 0; i < v.size(); ++i)
                {
                    flags[i] = v[i] ? 1 : 0;
                }
            },
            "Visibility of each cell block.")
        .def("color", &MeshObject::color, "field"_a = nb::none(), "component"_a = nb::none(), "part"_a = nb::none(),
             "cmap"_a = nb::none(), "range"_a = nb::none(), "legend"_a = nb::none(), "blocks"_a = false,
             nb::sig("def color(self, field: str | None = None, component: int | str | None = None, part: str | None = "
                     "None, cmap: str | None = None, range: tuple[float, float] | None = None, legend: bool | None = None, "
                     "blocks: bool = False) -> None"),
             R"(Colors the mesh by a point or cell data array, or in a solid color.

Parameters
----------
field : str, optional
    The array (point data first, then cell data). None: a solid color (or one color per cell
    block with ``blocks=True``).
component : int or {"x", "y", "z", "magnitude"}, optional
    For vector / tensor arrays: one component or the magnitude (the default).
part : {"real", "imag", "magnitude", "phase"}, optional
    For complex arrays (default: the magnitude); "phase" uses a cyclic color map over
    [-pi, pi].
cmap : str, optional
    A color map name (mesh_viewer.color_maps()).
range : (float, float), optional
    Fixed color range (kept over the time steps); default: the data range.
legend : bool, optional
    Show the color legend.
blocks : bool, default False
    With ``field=None``: one color per cell block.
)")
        .def("cells", &MeshObject::cells, "ids"_a, "block"_a = 0, "Cells of a cell block, by index in the block.")
        .def("blocks", &MeshObject::blocks, "ids"_a, "Whole cell blocks.")
        .def_prop_ro("num_steps", &MeshObject::num_steps, "The number of time steps (1 for a single mesh).")
        .def_prop_ro("times", &MeshObject::times, "The time of each step.")
        .def_prop_rw("step", &MeshObject::step, &MeshObject::set_step,
                     "Time step shown (time series; with several, all follow by time).")
        .def("harmonic", &MeshObject::harmonic, "steps_per_period"_a,
             "Shows the complex fields as a time series of real fields over one period (then set step).");

    nb::class_<GlyphsObject>(m, "GlyphsObject", "Arrows of a vector array of a mesh in a Figure.")
        .def("style", &GlyphsObject::style, "scale"_a = nb::none(), "length"_a = nb::none(),
             "thickness"_a = nb::none(), "color"_a = nb::none(), "cmap"_a = nb::none(), "range"_a = nb::none(),
             "reference"_a = nb::none(), "legend"_a = nb::none(), "same_scale"_a = nb::none(),
             "Display: scale (1: the longest arrow spans about one glyph spacing), length ('magnitude' or "
             "'uniform'), thickness, a solid color (RGBA) or a color map by magnitude with an optional range, "
             "whether that color map gets a legend, and whether time series use one scale for all steps.")
        .def_prop_ro("count", &GlyphsObject::count, "Number of arrows.")
        .def_prop_ro("reference", &GlyphsObject::reference,
                     "The magnitude drawn one glyph spacing long (at scale 1): fixed, or the longest arrow's "
                     "(of all steps with same_scale on a time series).")
        .def_prop_ro("magnitude_range", &GlyphsObject::magnitude_range, "(min, max) of |v| over the arrows.")
        .def_prop_rw(
            "visible", [](const GlyphsObject& g) { return g.glyphs().visible; },
            [](GlyphsObject& g, bool v) { g.glyphs().visible = v; }, "Whether the arrows are drawn.");

    nb::class_<MarksObject>(m, "MarksObject", "Marked nodes, edges or cells of a mesh in a Figure.")
        .def_prop_ro(
            "count", [](const MarksObject& mk) { return mk.set().count(); }, "The number of marked entities.")
        .def_prop_rw(
            "label", [](const MarksObject& mk) { return mk.set().label; },
            [](MarksObject& mk, const std::string& l) { mk.set().label = l; }, "The legend entry.")
        .def_prop_rw(
            "color", [](const MarksObject& mk) { return mk.set().color; },
            [](MarksObject& mk, const std::array<float, 4>& c) { mk.set().color = c; }, "RGBA, 0 to 1.")
        .def_prop_rw(
            "size", [](const MarksObject& mk) { return mk.set().size; },
            [](MarksObject& mk, float s) { mk.set().size = std::max(s, 0.0f); },
            "Diameter of marked nodes / width of marked edges [px]; 0: the default.")
        .def_prop_rw(
            "visible", [](const MarksObject& mk) { return mk.set().visible; },
            [](MarksObject& mk, bool v) { mk.set().visible = v; }, "Whether the marks are drawn.");
}

void bind_view(nb::module_& m)
{
    nb::class_<ViewRef>(m, "_View", "One view of a Figure: camera, display settings, which meshes it shows.")
        .def("camera", &ViewRef::camera, "view"_a = nb::none(), "direction"_a = nb::none(), "up"_a = nb::none(),
             "focus"_a = nb::none(), "zoom"_a = nb::none())
        .def("camera_state", &ViewRef::camera_state)
        .def("show_meshes", [](ViewRef& v, const nb::object& what) { v.set_shown(what, true); }, "what"_a)
        .def("hide_meshes", [](ViewRef& v, const nb::object& what) { v.set_shown(what, false); }, "what"_a)
        .def("shows", &ViewRef::shows, "mesh"_a)
        .def("color", &ViewRef::color, "mesh"_a, "field"_a = nb::none(), "component"_a = nb::none(),
             "part"_a = nb::none(), "cmap"_a = nb::none(), "range"_a = nb::none(), "legend"_a = nb::none(),
             "blocks"_a = false)
        .def_prop_rw("camera_linked", &ViewRef::linked, &ViewRef::set_linked)
        // display settings (RenderSettings)
        .def_prop_rw(
            "edges", [](ViewRef& f) { return f.settings().show_edges; },
            [](ViewRef& f, bool v) { f.settings().show_edges = v; })
        .def_prop_rw(
            "nodes", [](ViewRef& f) { return f.settings().show_nodes; },
            [](ViewRef& f, bool v) { f.settings().show_nodes = v; })
        .def_prop_rw(
            "surface", [](ViewRef& f) { return f.settings().show_surface; },
            [](ViewRef& f, bool v) { f.settings().show_surface = v; })
        .def_prop_rw(
            "lighting", [](ViewRef& f) { return f.settings().lighting; },
            [](ViewRef& f, bool v) { f.settings().lighting = v; })
        .def_prop_rw(
            "back_faces", [](ViewRef& f) { return f.settings().tint_back_faces; },
            [](ViewRef& f, bool v) { f.settings().tint_back_faces = v; })
        .def_prop_rw(
            "explode", [](ViewRef& f) { return f.settings().explode.enabled ? f.settings().explode.gap : 0.0f; },
            [](ViewRef& f, float gap) {
                if (gap < 0.0f || gap > 0.9f)
                {
                    throw std::invalid_argument("explode: a gap in [0, 0.9] (0: off)");
                }
                f.settings().explode.enabled = gap > 0.0f;
                if (gap > 0.0f)
                {
                    f.settings().explode.gap = gap;
                }
            })
        .def_prop_rw(
            "opacity", [](ViewRef& f) { return f.settings().surface_opacity; },
            [](ViewRef& f, float v) { f.settings().surface_opacity = std::clamp(v, 0.0f, 1.0f); })
        .def_prop_rw(
            "background", [](ViewRef& f) { return f.settings().background; },
            [](ViewRef& f, const std::array<float, 4>& v) { f.settings().background = v; })
        .def_prop_rw(
            "surface_color", [](ViewRef& f) { return f.settings().surface_color; },
            [](ViewRef& f, const std::array<float, 4>& v) { f.settings().surface_color = v; })
        .def_prop_rw(
            "edge_color", [](ViewRef& f) { return f.settings().edge_color; },
            [](ViewRef& f, const std::array<float, 4>& v) { f.settings().edge_color = v; })
        .def_prop_rw(
            "legend",
            [](ViewRef& f) -> nb::object {
                switch (f.settings().legend)
                {
                case LegendPlacement::Side:
                    return nb::str("right");
                case LegendPlacement::Overlay:
                    return nb::str("bottom-right");
                case LegendPlacement::OverlayTopRight:
                    return nb::str("top-right");
                case LegendPlacement::OverlayTopLeft:
                    return nb::str("top-left");
                case LegendPlacement::OverlayBottomLeft:
                    return nb::str("bottom-left");
                default:
                    return nb::none();
                }
            },
            [](ViewRef& f, const std::optional<std::string>& v) {
                const std::string s = v ? normalized(*v) : std::string("none");
                if (s == "none")
                {
                    f.settings().legend = LegendPlacement::Hidden;
                }
                else if (s == "right")
                {
                    f.settings().legend = LegendPlacement::Side;
                }
                else if (s == "inside" || s == "bottomright")
                {
                    f.settings().legend = LegendPlacement::Overlay;
                }
                else if (s == "topright")
                {
                    f.settings().legend = LegendPlacement::OverlayTopRight;
                }
                else if (s == "topleft")
                {
                    f.settings().legend = LegendPlacement::OverlayTopLeft;
                }
                else if (s == "bottomleft")
                {
                    f.settings().legend = LegendPlacement::OverlayBottomLeft;
                }
                else
                {
                    throw std::invalid_argument(
                        "legend: 'right', 'inside' / 'bottom-right', 'top-right', 'top-left', 'bottom-left', or None");
                }
            })
        .def_prop_rw(
            "highlight_color", [](ViewRef& f) { return f.settings().highlight.color; },
            [](ViewRef& f, const std::array<float, 4>& v) { f.settings().highlight.color = v; });
}

void bind_figure(nb::module_& m)
{
    nb::class_<Figure>(m, "_Figure")
        .def(nb::init<uint32_t, uint32_t, int, int>(), "width"_a, "height"_a, "rows"_a = 1, "columns"_a = 1)
        .def_rw("width", &Figure::m_width)
        .def_rw("height", &Figure::m_height)
        .def_rw("title", &Figure::title)
        .def("add", &Figure::add, "data"_a, "name"_a = nb::none(), "views"_a = nb::none())
        .def("view", &Figure::view, "index"_a)
        .def("mark", &Figure::mark, "mesh"_a, "kind"_a, "ids"_a, "edges"_a, "faces"_a, "block"_a, "color"_a, "label"_a,
             "size"_a, "views"_a = nb::none())
        .def("add_glyphs", &Figure::add_glyphs, "mesh"_a, "field"_a = nb::none(), "phase"_a = 0.0,
             "thinning"_a = "even",
             "max_glyphs"_a = 20000, "stride"_a = 10, "surface_only"_a = true, "views"_a = nb::none())
        .def_prop_ro("num_views", &Figure::num_views)
        .def_prop_ro("shape", &Figure::shape)
        .def("highlight", &Figure::highlight, "what"_a)
        .def("clear_highlight", &Figure::clear_highlight)
        .def("show", &Figure::show, "screenshot"_a = "", "full"_a = false, "play"_a = false, "fps"_a = nb::none(),
             "screenshot_window"_a = false)
        .def_prop_ro("times", &Figure::times)
        .def_prop_rw("time", &Figure::time, &Figure::set_time)
        .def(
            "render",
            [](Figure& f, std::optional<uint32_t> w, std::optional<uint32_t> h) { return to_numpy(f.render(w, h)); },
            "width"_a = nb::none(), "height"_a = nb::none());
}

} // namespace

NB_MODULE(_core, m)
{
    // registers mesh_io.Mesh, which Figure.add takes
    nb::module_::import_("mesh_io");
    m.doc() = "mesh_viewer._core: offscreen rendering of meshes (use the package mesh_viewer)";

    // Notebooks: warnings and errors only, unless asked (set_log_level("info")).
    logging::Logger::instance().set_min_level(logging::Level::Warning);

    bind_free_functions(m);
    bind_scene_handles(m);
    bind_view(m);
    bind_figure(m);
}

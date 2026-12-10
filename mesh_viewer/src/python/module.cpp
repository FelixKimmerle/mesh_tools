// Python bindings of mesh_viewer (nanobind): mesh_viewer._core, wrapped by the package
// mesh_viewer (src/python/mesh_viewer/__init__.py).
//
// A Figure is a scene (its own meshes on the GPU) with one view (camera + display settings),
// rendered offscreen into images: no window, no display needed. Meshes are mesh_io.Mesh objects
// (the type mesh_io binds, shared through nanobind) or files. Design: docs/python_viewer.md.
#include "app/application.hpp"
#include "core/cell_geometry.hpp"
#include "log/log.hpp"
#include "offscreen/offscreen_renderer.hpp"
#include "platform/paths.hpp"
#include "render/color_map.hpp"
#include "render/png.hpp"
#include "scene/scene.hpp"
#include "vulkan/context.hpp"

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
struct Runtime
{
    // With the window surface extensions when the driver has them (no display needed): images
    // offscreen, and Figure.show() can open a window on the same context and scenes.
    VulkanContext ctx{VulkanContext::available_surface_extensions()};
    OffscreenRenderer renderer{ctx};

    static Runtime& get()
    {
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
        if (!field)
        {
            o.set_solid_coloring(blocks);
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
            o.set_color_by(association, *field, component.is_none() ? proc::magnitude_component
                                                                    : parse_component(component));
            if (part)
            {
                o.color.complex_part = parse_part(*part);
                o.color.range = data_range(mesh, o.color);
            }
        }
        if (cmap)
        {
            o.color.color_map = parse_color_map(*cmap);
        }
        if (range)
        {
            o.color.range = {};
            o.color.range.add(range->first);
            o.color.range.add(range->second);
            if (o.time_series)
            {
                o.time_series->lock_color_range = true; // keep it over the time steps
            }
        }
        if (legend)
        {
            o.color.show_legend = *legend;
        }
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

// How the camera is set up: applied at render time, when the scene (and its bounds) is final.
struct CameraSpec
{
    std::optional<ViewPreset> preset;
    std::optional<Eigen::Vector3f> direction;
    std::optional<Eigen::Vector3f> up;
    std::vector<SelectionItem> focus;
    float zoom = 1.0f;
};

class Figure
{
  public:
    Figure(uint32_t width, uint32_t height) : m_width(width), m_height(height)
    {
        if (width == 0 || height == 0)
        {
            throw std::invalid_argument("width and height must be positive");
        }
        m_scene = std::make_shared<Scene>(Runtime::get().ctx);
        m_view = std::make_shared<View>();
        m_camera.preset = ViewPreset::Isometric;
    }

    MeshObject add(const nb::object& data, const std::optional<std::string>& name)
    {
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
        return MeshObject(m_scene, obj->id);
    }

    void camera(const std::optional<std::string>& view, const std::optional<std::array<double, 3>>& direction,
                const std::optional<std::array<double, 3>>& up, const nb::object& focus, std::optional<double> zoom)
    {
        m_camera_from_window = false; // set up from here again
        if (view)
        {
            m_camera.preset = parse_view(*view);
            m_camera.direction.reset();
        }
        if (direction)
        {
            m_camera.direction = vec3(*direction);
            m_camera.preset.reset();
        }
        if (up)
        {
            m_camera.up = vec3(*up);
        }
        if (!focus.is_none())
        {
            m_camera.focus = items_of(focus);
        }
        if (zoom)
        {
            if (*zoom <= 0.0)
            {
                throw std::invalid_argument("zoom must be positive");
            }
            m_camera.zoom = float(*zoom);
        }
    }

    nb::dict camera_state()
    {
        apply_camera();
        const Camera& c = m_view->camera;
        nb::dict d;
        auto list = [](const Eigen::Vector3f& v) { return std::array<double, 3>{v.x(), v.y(), v.z()}; };
        d["position"] = list(c.position());
        d["target"] = list(c.target);
        d["up"] = list(c.up());
        d["distance"] = double(c.distance);
        return d;
    }

    void highlight(const nb::object& what)
    {
        for (const SelectionItem& item : items_of(what))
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
        settle(*m_scene, m_view->settings);
        apply_camera();
        return Runtime::get().renderer.render(*m_scene, *m_view, m_selection, w, h, false, title);
    }

    // A window on this figure (reduced UI, a button switches to the full app); blocks until it
    // is closed. Camera, selection and display settings changed there stay in the figure.
    // `screenshot` (tests): save the window's 3D view as PNG once everything is drawn, then close.
    void show(const std::string& screenshot = {}, bool full = false)
    {
        Runtime& runtime = Runtime::get();
        if (!runtime.ctx.swapchain_support())
        {
            throw std::runtime_error(
                "this Vulkan driver cannot open windows (no window surface extensions); use images");
        }
        apply_camera();
        ApplicationConfig config;
        config.window.title = title.empty() ? std::string("mesh_viewer") : title;
        config.window.width = int(std::max<uint32_t>(m_width, 960));
        config.window.height = int(std::max<uint32_t>(m_height, 640));
        config.startup_sphere = false;
        config.log_file = false;
        config.reduced_ui = !full;
        config.screenshot = screenshot;
        {
            nb::gil_scoped_release release;
            Application app(config, ExternalSession{runtime.ctx, m_scene, m_view, m_selection});
            app.run();
        }
        m_camera_from_window = true; // keep where the user left the camera
    }

    RenderSettings& settings()
    {
        return m_view->settings;
    }
    uint32_t m_width, m_height;
    std::string title; // drawn centered above the 3D view

  private:
    std::vector<SelectionItem> items_of(const nb::object& what) const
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
            if (owner != m_scene.get())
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

    // Orientation first (keeps target / distance), then framing (keeps the orientation).
    void apply_camera()
    {
        settle(*m_scene, m_view->settings);
        Camera& c = m_view->camera;
        if (const auto bounds = m_scene->bounds())
        {
            c.set_scene_bounds(bounds->first, bounds->second);
        }
        if (m_camera_from_window)
        {
            return;
        }
        if (m_camera.preset)
        {
            c.set_view(*m_camera.preset, false);
        }
        if (m_camera.direction)
        {
            Eigen::Vector3f up = m_camera.up.value_or(Eigen::Vector3f::UnitZ());
            if (std::abs(m_camera.direction->normalized().dot(up.normalized())) > 0.999f)
            {
                up = Eigen::Vector3f::UnitY(); // looking along the up axis
            }
            c.look_along(*m_camera.direction, up, false);
        }
        else if (m_camera.up && m_camera.preset)
        {
            c.look_along(c.forward(), *m_camera.up, false);
        }
        Selection focus;
        focus.items = m_camera.focus;
        if (const auto b = m_scene->selection_bounds(focus); b && !focus.empty())
        {
            c.frame(b->first, b->second, false);
        }
        else
        {
            c.fit(false);
        }
        c.distance /= m_camera.zoom;
    }

    std::shared_ptr<Scene> m_scene;
    std::shared_ptr<View> m_view; // shared with the window of show()
    Selection m_selection;
    CameraSpec m_camera;
    bool m_camera_from_window = false; // the camera is where show()'s window left it
    int m_unnamed = 0;
};

nb::ndarray<nb::numpy, uint8_t> to_numpy(RgbaImage&& img)
{
    auto* data = new std::vector<uint8_t>(std::move(img.rgba));
    nb::capsule owner(data, [](void* p) noexcept { delete static_cast<std::vector<uint8_t>*>(p); });
    return nb::ndarray<nb::numpy, uint8_t>(data->data(), {size_t(img.height), size_t(img.width), size_t(4)}, owner);
}

} // namespace

NB_MODULE(_core, m)
{
    // registers mesh_io.Mesh, which Figure.add takes
    nb::module_::import_("mesh_io");
    m.doc() = "mesh_viewer._core: offscreen rendering of meshes (use the package mesh_viewer)";

    // Notebooks: warnings and errors only, unless asked (set_log_level("info")).
    logging::Logger::instance().set_min_level(logging::Level::Warning);

    m.def("_set_data_dir", [](const std::string& dir) { set_data_dir(dir); }, "dir"_a,
          "Where the package's shaders/ and res/ are (called by mesh_viewer/__init__.py).");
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

    nb::class_<Cells>(m, "Cells", "Cells or cell blocks of one mesh (for focus and highlight).")
        .def_prop_ro("count", [](const Cells& c) { return c.items.size(); })
        .def("__len__", [](const Cells& c) { return c.items.size(); });

    nb::class_<MeshObject>(m, "MeshObject", "A mesh shown in a Figure.")
        .def_prop_rw(
            "name", [](const MeshObject& o) { return o.obj().name; },
            [](MeshObject& o, const std::string& n) { o.obj().name = n; })
        .def_prop_rw(
            "visible", [](const MeshObject& o) { return o.obj().visible; },
            [](MeshObject& o, bool v) { o.obj().visible = v; })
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
             "Colors by a point or cell data array (None: solid color, or block colors with blocks=True).")
        .def("cells", &MeshObject::cells, "ids"_a, "block"_a = 0, "Cells of a cell block, by index in the block.")
        .def("blocks", &MeshObject::blocks, "ids"_a, "Whole cell blocks.")
        .def_prop_ro("num_steps", &MeshObject::num_steps)
        .def_prop_ro("times", &MeshObject::times)
        .def_prop_rw("step", &MeshObject::step, &MeshObject::set_step,
                     "Time step shown (time series; with several, all follow by time).")
        .def("harmonic", &MeshObject::harmonic, "steps_per_period"_a,
             "Shows the complex fields as a time series of real fields over one period (then set step).");

    nb::class_<Figure>(m, "_Figure")
        .def(nb::init<uint32_t, uint32_t>(), "width"_a, "height"_a)
        .def_rw("width", &Figure::m_width)
        .def_rw("height", &Figure::m_height)
        .def("add", &Figure::add, "data"_a, "name"_a = nb::none())
        .def("camera", &Figure::camera, "view"_a = nb::none(), "direction"_a = nb::none(), "up"_a = nb::none(),
             "focus"_a = nb::none(), "zoom"_a = nb::none())
        .def("camera_state", &Figure::camera_state)
        .def("highlight", &Figure::highlight, "what"_a)
        .def("clear_highlight", &Figure::clear_highlight)
        .def("show", &Figure::show, "screenshot"_a = "", "full"_a = false)
        .def(
            "render",
            [](Figure& f, std::optional<uint32_t> w, std::optional<uint32_t> h) { return to_numpy(f.render(w, h)); },
            "width"_a = nb::none(), "height"_a = nb::none())
        // display settings (RenderSettings)
        .def_prop_rw(
            "edges", [](Figure& f) { return f.settings().show_edges; },
            [](Figure& f, bool v) { f.settings().show_edges = v; })
        .def_prop_rw(
            "nodes", [](Figure& f) { return f.settings().show_nodes; },
            [](Figure& f, bool v) { f.settings().show_nodes = v; })
        .def_prop_rw(
            "surface", [](Figure& f) { return f.settings().show_surface; },
            [](Figure& f, bool v) { f.settings().show_surface = v; })
        .def_prop_rw(
            "lighting", [](Figure& f) { return f.settings().lighting; },
            [](Figure& f, bool v) { f.settings().lighting = v; })
        .def_prop_rw(
            "back_faces", [](Figure& f) { return f.settings().tint_back_faces; },
            [](Figure& f, bool v) { f.settings().tint_back_faces = v; })
        .def_prop_rw(
            "explode", [](Figure& f) { return f.settings().explode.enabled ? f.settings().explode.gap : 0.0f; },
            [](Figure& f, float gap) {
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
            "opacity", [](Figure& f) { return f.settings().surface_opacity; },
            [](Figure& f, float v) { f.settings().surface_opacity = std::clamp(v, 0.0f, 1.0f); })
        .def_prop_rw(
            "background", [](Figure& f) { return f.settings().background; },
            [](Figure& f, const std::array<float, 4>& v) { f.settings().background = v; })
        .def_prop_rw(
            "surface_color", [](Figure& f) { return f.settings().surface_color; },
            [](Figure& f, const std::array<float, 4>& v) { f.settings().surface_color = v; })
        .def_prop_rw(
            "edge_color", [](Figure& f) { return f.settings().edge_color; },
            [](Figure& f, const std::array<float, 4>& v) { f.settings().edge_color = v; })
        .def_rw("title", &Figure::title)
        .def_prop_rw(
            "legend",
            [](Figure& f) -> nb::object {
                switch (f.settings().legend)
                {
                case LegendPlacement::Side:
                    return nb::str("right");
                case LegendPlacement::Overlay:
                    return nb::str("inside");
                default:
                    return nb::none();
                }
            },
            [](Figure& f, const std::optional<std::string>& v) {
                const std::string s = v ? normalized(*v) : std::string("none");
                if (s == "none")
                {
                    f.settings().legend = LegendPlacement::Hidden;
                }
                else if (s == "right")
                {
                    f.settings().legend = LegendPlacement::Side;
                }
                else if (s == "inside")
                {
                    f.settings().legend = LegendPlacement::Overlay;
                }
                else
                {
                    throw std::invalid_argument("legend: 'right' (beside the view), 'inside' (over it) or None");
                }
            })
        .def_prop_rw(
            "highlight_color", [](Figure& f) { return f.settings().highlight.color; },
            [](Figure& f, const std::array<float, 4>& v) { f.settings().highlight.color = v; });
}

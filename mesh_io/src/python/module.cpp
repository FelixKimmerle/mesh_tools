// Python bindings of mesh_io (nanobind).
//
// Everything that is a std::variant in C++ (point coordinates, connectivity,
// data arrays) is exposed as a NumPy array:
//   * reading gives a *view* without copying; the array holds a reference to the
//     mesh (nanobind owner), so it stays valid even after the mesh variable is gone;
//   * assigning copies the array into the mesh and keeps its dtype (float32 stays
//     float32, int8 stays int8, ..., complex128 stays complex).
// Data arrays with one component are 1D (n,), others 2D (n, components), like meshio.
//
// Mesh.point_data / Mesh.field_data / CellBlock.cell_data are live mappings
// (FieldMap): `mesh.point_data["T"] = np.zeros(n)` changes the mesh.
#include "formats/io_vtu.hpp"
#include <mesh_io.hpp>

#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <algorithm>
#include <cctype>
#include <complex>
#include <cstring>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <variant>

namespace nb = nanobind;
using namespace mesh_tools;

namespace
{

// ---------------------------------------------------------------------------
// C++ vector -> NumPy view
// ---------------------------------------------------------------------------

// `owner` is the Python object that keeps the vector alive (the mesh or a part of it).
template <typename T> nb::object vector_view(std::vector<T>& values, size_t columns, nb::handle owner, bool flatten_1d)
{
    columns = std::max<size_t>(columns, 1);
    if (flatten_1d && columns == 1)
    {
        const size_t shape[1] = {values.size()};
        return nb::cast(nb::ndarray<nb::numpy, T>(values.data(), 1, shape, owner), nb::rv_policy::reference);
    }
    const size_t shape[2] = {values.size() / columns, columns};
    return nb::cast(nb::ndarray<nb::numpy, T>(values.data(), 2, shape, owner), nb::rv_policy::reference);
}

template <typename Variant> nb::object variant_view(Variant& variant, size_t columns, nb::handle owner, bool flatten_1d)
{
    return std::visit([&](auto& values) { return vector_view(values, columns, owner, flatten_1d); }, variant);
}

// ---------------------------------------------------------------------------
// NumPy array -> C++ vector (copy)
// ---------------------------------------------------------------------------

using AnyArray = nb::ndarray<nb::ro, nb::c_contig, nb::device::cpu>;

size_t columns_of(const AnyArray& a)
{
    if (a.ndim() == 1)
        return 1;
    if (a.ndim() == 2)
        return a.shape(1);
    throw nb::value_error("expected a 1D or 2D array");
}

template <typename T> std::vector<T> copy_as(const AnyArray& a)
{
    std::vector<T> out(a.size());
    if (!out.empty())
        std::memcpy(out.data(), a.data(), out.size() * sizeof(T));
    return out;
}

template <typename T, typename Variant> struct has_alternative;
template <typename T, typename... Ts>
struct has_alternative<T, std::variant<Ts...>> : std::bool_constant<(std::is_same_v<T, Ts> || ...)>
{
};

// The array's data as the Variant alternative of the same dtype (others are rejected).
template <typename Variant> Variant array_to_variant(const AnyArray& a)
{
    const nb::dlpack::dtype dt = a.dtype();
    Variant result;
    bool matched = false;
    auto try_type = [&]<typename T>() {
        if constexpr (has_alternative<std::vector<T>, Variant>::value)
        {
            if (!matched && dt == nb::dtype<T>())
            {
                result = copy_as<T>(a);
                matched = true;
            }
        }
    };
    try_type.template operator()<int8_t>();
    try_type.template operator()<uint8_t>();
    try_type.template operator()<int16_t>();
    try_type.template operator()<uint16_t>();
    try_type.template operator()<int32_t>();
    try_type.template operator()<uint32_t>();
    try_type.template operator()<int64_t>();
    try_type.template operator()<uint64_t>();
    try_type.template operator()<float>();
    try_type.template operator()<double>();
    try_type.template operator()<std::complex<double>>();
    if (!matched)
        throw nb::type_error("unsupported array dtype here (points: float32 / float64, connectivity: int32 / "
                             "int64 / uint32 / uint64, data: any integer, float32 / float64, complex128)");
    return result;
}

Field make_field(const std::string& name, const AnyArray& a)
{
    Field f;
    f.name = name;
    f.num_components = columns_of(a);
    f.data = array_to_variant<DataVariant>(a);
    return f;
}

// ---------------------------------------------------------------------------
// Element types
// ---------------------------------------------------------------------------

struct NamedType
{
    const char* friendly; // mesh_io name
    const char* meshio;   // meshio name
    ElementType type;
};
constexpr NamedType named_types[] = {
    {"Point", "vertex", elements::Point},         {"Line", "line", elements::Line},
    {"Triangle", "triangle", elements::Triangle}, {"Quad", "quad", elements::Quad},
    {"Tetrahedron", "tetra", elements::Tet},      {"Pyramid", "pyramid", elements::Pyramid},
    {"Wedge", "wedge", elements::Wedge},          {"Hexahedron", "hexahedron", elements::Hex},
};

std::string lower(std::string s)
{
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return char(std::tolower(c)); });
    return s;
}

ElementType element_type_from_name(const std::string& name)
{
    const std::string key = lower(name);
    for (const auto& t : named_types)
        if (key == lower(t.friendly) || key == t.meshio)
            return t.type;
    throw nb::value_error(("unknown element type '" + name + "'").c_str());
}

const char* meshio_name(const ElementType& type)
{
    for (const auto& t : named_types)
        if (t.type == type)
            return t.meshio;
    return "unknown";
}

size_t num_cells(const DynamicMesh::CellBlock& b)
{
    const size_t n = std::visit([](const auto& v) { return v.size(); }, b.connectivity);
    return n / std::max<size_t>(b.element_type.num_linear_nodes, 1);
}

DynamicMesh::CellBlock make_block(const std::string& type, const AnyArray& connectivity, const std::string& name)
{
    DynamicMesh::CellBlock block;
    block.element_type = element_type_from_name(type);
    block.name = name.empty() ? block.element_type.get_friendly_name() + "_block" : name;
    if (connectivity.ndim() == 2 && connectivity.shape(1) != block.element_type.num_linear_nodes)
        throw nb::value_error("connectivity needs one column per cell node");
    if (connectivity.size() % block.element_type.num_linear_nodes != 0)
        throw nb::value_error("connectivity size is not a multiple of the nodes per cell");
    block.connectivity = array_to_variant<IndexVariant>(connectivity);
    return block;
}

// Keyword arguments -> IOArgs. bool before int: bool is an int in Python.
io::IOArgs to_ioargs(const nb::kwargs& kwargs)
{
    io::IOArgs args;
    for (auto item : kwargs)
    {
        const std::string key = nb::cast<std::string>(item.first);
        if (nb::isinstance<bool>(item.second))
            args[key] = nb::cast<bool>(item.second);
        else if (nb::isinstance<int>(item.second))
            args[key] = nb::cast<int>(item.second);
        else if (nb::isinstance<float>(item.second))
            args[key] = nb::cast<double>(item.second);
        else if (nb::isinstance<nb::str>(item.second))
            args[key] = nb::cast<std::string>(item.second);
        else
            throw nb::type_error(("unsupported keyword argument type: " + key).c_str());
    }
    return args;
}

// ---------------------------------------------------------------------------
// FieldMap: live dict-like view of point / cell / field data
// ---------------------------------------------------------------------------

struct FieldMap
{
    std::unordered_map<std::string, Field>* map = nullptr;

    std::vector<std::string> sorted_keys() const
    {
        std::vector<std::string> keys;
        for (const auto& [k, v] : *map)
            keys.push_back(k);
        std::sort(keys.begin(), keys.end());
        return keys;
    }
};

nb::object field_view(nb::handle self, Field& field)
{
    return variant_view(field.data, field.num_components, self, true);
}

} // namespace

NB_MODULE(mesh_io, m)
{
    m.doc() = "Mesh reading / writing (VTU); arrays are exposed as NumPy arrays without copying.";
    mesh_tools::io::vtu::register_format();

    nb::class_<FieldMap>(m, "FieldMap",
                         "Live mapping name -> NumPy array of point / cell / field data. Items are views into the "
                         "mesh; assigning an array copies it into the mesh.")
        .def("__len__", [](const FieldMap& f) { return f.map->size(); })
        .def("__contains__", [](const FieldMap& f, const std::string& key) { return f.map->contains(key); })
        .def("__getitem__",
             [](nb::handle self, const std::string& key) {
                 FieldMap& f = nb::cast<FieldMap&>(self);
                 const auto it = f.map->find(key);
                 if (it == f.map->end())
                     throw nb::key_error(key.c_str());
                 return field_view(self, it->second);
             })
        .def("__setitem__",
             [](FieldMap& f, const std::string& key, const AnyArray& array) { (*f.map)[key] = make_field(key, array); })
        .def("__delitem__",
             [](FieldMap& f, const std::string& key) {
                 if (f.map->erase(key) == 0)
                     throw nb::key_error(key.c_str());
             })
        .def("keys", [](const FieldMap& f) { return f.sorted_keys(); })
        .def("__iter__",
             [](const FieldMap& f) {
                 nb::list keys;
                 for (const auto& k : f.sorted_keys())
                     keys.append(k);
                 return nb::iter(keys);
             })
        .def("items",
             [](nb::handle self) {
                 FieldMap& f = nb::cast<FieldMap&>(self);
                 nb::list items;
                 for (const auto& k : f.sorted_keys())
                     items.append(nb::make_tuple(k, field_view(self, f.map->at(k))));
                 return items;
             })
        .def("to_dict",
             [](nb::handle self) {
                 FieldMap& f = nb::cast<FieldMap&>(self);
                 nb::dict d;
                 for (const auto& k : f.sorted_keys())
                     d[k.c_str()] = field_view(self, f.map->at(k));
                 return d;
             })
        .def("__repr__", [](const FieldMap& f) {
            std::string s = "FieldMap(";
            for (const auto& k : f.sorted_keys())
                s += (s.size() > 9 ? ", " : "") + k + ": " + std::to_string(f.map->at(k).num_components) + " comp.";
            return s + ")";
        });

    nb::class_<DynamicMesh::CellBlock>(m, "CellBlock")
        .def_rw("name", &DynamicMesh::CellBlock::name)
        .def_prop_ro("element_type", [](const DynamicMesh::CellBlock& b) { return b.element_type.get_friendly_name(); })
        .def_prop_ro("meshio_type",
                     [](const DynamicMesh::CellBlock& b) { return std::string(meshio_name(b.element_type)); })
        .def_prop_ro("nodes_per_cell",
                     [](const DynamicMesh::CellBlock& b) { return int(b.element_type.num_linear_nodes); })
        .def_prop_ro("num_cells", [](const DynamicMesh::CellBlock& b) { return num_cells(b); })
        .def_prop_rw(
            "connectivity",
            [](nb::handle self) {
                auto& b = nb::cast<DynamicMesh::CellBlock&>(self);
                return variant_view(b.connectivity, b.element_type.num_linear_nodes, self, false);
            },
            [](DynamicMesh::CellBlock& b, const AnyArray& a) {
                b = [&] {
                    DynamicMesh::CellBlock n = make_block(b.element_type.get_friendly_name(), a, b.name);
                    n.cell_data = std::move(b.cell_data);
                    return n;
                }();
            },
            "(num_cells, nodes_per_cell) view, in mesh_io's node order ('prism order', e.g. a quad's loop is "
            "0-1-3-2), which differs from VTK / meshio for quads, pyramids, wedges and hexahedra.")
        .def_prop_ro(
            "cell_data", [](DynamicMesh::CellBlock& b) { return FieldMap{&b.cell_data}; }, nb::keep_alive<0, 1>())
        .def("__repr__", [](const DynamicMesh::CellBlock& b) {
            return "CellBlock('" + b.name + "', " + b.element_type.get_friendly_name() + ", " +
                   std::to_string(num_cells(b)) + " cells)";
        });

    nb::class_<DynamicMesh>(m, "Mesh")
        .def(nb::init<>())
        .def(
            "__init__",
            [](DynamicMesh* self, const AnyArray& points, nb::object cells) {
                new (self) DynamicMesh();
                if (points.ndim() != 2 || points.shape(1) != 3)
                    throw nb::value_error("points must have shape (n, 3)");
                self->points = array_to_variant<CoordsVariant>(points);
                if (!cells.is_none())
                    for (nb::handle item : cells)
                    {
                        auto pair = nb::cast<nb::tuple>(item);
                        self->cell_blocks.push_back(
                            make_block(nb::cast<std::string>(pair[0]), nb::cast<AnyArray>(pair[1]), ""));
                    }
            },
            nb::arg("points"), nb::arg("cells") = nb::none(),
            "Mesh(points, cells=[('tetra', conn), ...]): points (n, 3) float32 / float64; connectivity "
            "(num_cells, nodes_per_cell) integer arrays in mesh_io node order. Element types: vertex, line, "
            "triangle, quad, tetra, pyramid, wedge, hexahedron (or the mesh_io names).")
        .def_prop_rw(
            "points", [](nb::handle self) { return variant_view(nb::cast<DynamicMesh&>(self).points, 3, self, false); },
            [](DynamicMesh& mesh, const AnyArray& a) {
                if (a.ndim() != 2 || a.shape(1) != 3)
                    throw nb::value_error("points must have shape (n, 3)");
                mesh.points = array_to_variant<CoordsVariant>(a);
            },
            "(n, 3) view of the point coordinates (float32 or float64).")
        .def_prop_ro(
            "num_points",
            [](const DynamicMesh& mesh) { return std::visit([](const auto& v) { return v.size() / 3; }, mesh.points); })
        .def_prop_ro(
            "cell_blocks",
            [](nb::handle self) {
                auto& mesh = nb::cast<DynamicMesh&>(self);
                nb::list blocks;
                for (auto& b : mesh.cell_blocks)
                    blocks.append(nb::cast(&b, nb::rv_policy::reference_internal, self));
                return blocks;
            },
            "Cell blocks: live references into the mesh (do not keep them across add_cells / "
            "remove_cell_block, which may move the blocks).")
        .def(
            "add_cells",
            [](DynamicMesh& mesh, const std::string& type, const AnyArray& connectivity, const std::string& name) {
                mesh.cell_blocks.push_back(make_block(type, connectivity, name));
            },
            nb::arg("type"), nb::arg("connectivity"), nb::arg("name") = "")
        .def("remove_cell_block",
             [](DynamicMesh& mesh, size_t index) {
                 if (index >= mesh.cell_blocks.size())
                     throw nb::index_error();
                 mesh.cell_blocks.erase(mesh.cell_blocks.begin() + std::ptrdiff_t(index));
             })
        .def_prop_ro(
            "point_data", [](DynamicMesh& mesh) { return FieldMap{&mesh.point_data}; }, nb::keep_alive<0, 1>())
        .def_prop_ro(
            "field_data", [](DynamicMesh& mesh) { return FieldMap{&mesh.field_data}; }, nb::keep_alive<0, 1>())
        .def("merge_complex", &DynamicMesh::merge_complex,
             "Merges '<name>_real' / '<name>_imag' array pairs into complex arrays.")
        .def("__str__", [](const DynamicMesh& mesh) { return std::format("{}", mesh); })
        .def("__repr__", [](const DynamicMesh& mesh) { return std::format("{}", mesh); })
        .def(
            "write",
            [](const DynamicMesh& self, const std::string& filepath, nb::kwargs kwargs) {
                io::write(self, filepath, to_ioargs(kwargs));
            },
            nb::arg("filepath"), nb::arg("kwargs"));

    m.def(
        "read", [](const std::string& filepath, nb::kwargs kwargs) { return io::read(filepath, to_ioargs(kwargs)); },
        nb::arg("filepath"), nb::arg("kwargs"),
        "Reads a mesh, e.g. read('a.vtu', skip_unsupported_cells=True, merge_complex=True).");
    m.def(
        "write",
        [](const DynamicMesh& mesh, const std::string& filepath, nb::kwargs kwargs) {
            io::write(mesh, filepath, to_ioargs(kwargs));
        },
        nb::arg("mesh"), nb::arg("filepath"), nb::arg("kwargs"),
        "Writes a mesh, e.g. write(mesh, 'a.vtu', format='appended', compress=True).");
}

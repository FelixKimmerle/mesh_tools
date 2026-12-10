// Python bindings of mesh_io (nanobind) — drop-in compatible with nschloe/meshio.
//
// Everything that is a std::variant in C++ (point coordinates, connectivity,
// data arrays) is exposed as a NumPy array:
//   * reading gives a *view* without copying wherever node order matches; the
//     array holds a reference to the mesh (nanobind owner), so it stays valid
//     even after the mesh variable is gone;
//   * assigning copies the array into the mesh and keeps its dtype (float32 stays
//     float32, int8 stays int8, ..., complex128 stays complex).
// Data arrays with one component are 1D (n,), others 2D (n, components), like meshio.
//
// Node ordering:
//   * CellBlock.data, Mesh.cells_dict, Mesh.get_cells_type(), CellBlock(type, data),
//     Mesh(points, cells), and Mesh.add_cells() use standard VTK / meshio cyclic
//     node order (quad 0-1-2-3, pyramid 0-1-2-3-4, hex 0-1-2-3-4-5-6-7).
//   * CellBlock.connectivity exposes a zero-copy view in mesh_io's internal C++
//     "prism order" (e.g. quad 0-1-3-2).
//
// Mesh.point_data / Mesh.field_data / CellBlock.cell_data (FieldMap) and
// Mesh.cell_data (CellDataMap, meshio's dict[str, list[ndarray]] layout) are
// live mappings backed directly by the C++ mesh.
#include "docs.hpp"

#include <element_type.hpp>
#include <mesh_io.hpp>
#include <time_series.hpp>

#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <algorithm>
#include <cctype>
#include <complex>
#include <cstring>
#include <set>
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
// Path & NumPy helpers
// ---------------------------------------------------------------------------

std::string to_filepath(nb::handle obj)
{
    if (nb::isinstance<nb::str>(obj))
    {
        return nb::cast<std::string>(obj);
    }
    nb::object os = nb::module_::import_("os");
    return nb::cast<std::string>(os.attr("fspath")(obj));
}

nb::module_ np_module()
{
    return nb::module_::import_("numpy");
}

using AnyArray = nb::ndarray<nb::ro, nb::c_contig, nb::device::cpu>;

// Coerces any array-like (list, non-contiguous slice, numpy array) into a
// C-contiguous CPU ndarray, keeping the returned Python object alive alongside
// the extracted AnyArray.
struct CoercedArray
{
    nb::object owner;
    AnyArray view;
};

CoercedArray coerce_array(nb::handle obj, bool allow_float_promote = false)
{
    nb::object arr;
    AnyArray direct;
    if (nb::try_cast<AnyArray>(obj, direct))
    {
        arr = nb::borrow(obj);
    }
    else
    {
        arr = np_module().attr("ascontiguousarray")(obj);
        if (!nb::try_cast<AnyArray>(arr, direct))
        {
            throw nb::type_error("unsupported array dtype (expected numeric NumPy array or array-like)");
        }
    }

    if (allow_float_promote && direct.dtype() != nb::dtype<float>() && direct.dtype() != nb::dtype<double>())
    {
        arr = np_module().attr("ascontiguousarray")(arr, nb::arg("dtype") = np_module().attr("float64"));
        direct = nb::cast<AnyArray>(arr);
    }
    return {std::move(arr), direct};
}

// ---------------------------------------------------------------------------
// C++ vector -> NumPy view / reordered array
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

// Returns a newly owned 2D NumPy array with each row permuted by `perm`.
template <typename T> nb::object permuted_2d_copy(const std::vector<T>& src, std::span<const int> perm)
{
    const size_t cols = perm.size();
    const size_t rows = cols > 0 ? src.size() / cols : 0;
    T* buf = new T[rows * cols];
    for (size_t r = 0; r < rows; ++r)
    {
        for (size_t c = 0; c < cols; ++c)
        {
            buf[r * cols + c] = src[r * cols + static_cast<size_t>(perm[c])];
        }
    }
    nb::capsule deleter(buf, [](void* p) noexcept { delete[] static_cast<T*>(p); });
    const size_t shape[2] = {rows, cols};
    return nb::cast(nb::ndarray<nb::numpy, T>(buf, 2, shape, deleter));
}

// Connectivity in VTK / meshio cyclic node order: zero-copy view when node
// order is identical, reordered copy for Quad / Pyramid / Hex.
nb::object vtk_order_connectivity(DynamicMesh::CellBlock& b, nb::handle owner)
{
    if (!needs_vtk_reorder(b.element_type))
    {
        return variant_view(b.connectivity, b.element_type.num_linear_nodes, owner, false);
    }
    const auto perm = to_vtk_order(b.element_type);
    return std::visit([&](const auto& vec) { return permuted_2d_copy(vec, perm); }, b.connectivity);
}

// ---------------------------------------------------------------------------
// NumPy array -> C++ vector (copy, optional column permutation)
// ---------------------------------------------------------------------------

size_t columns_of(const AnyArray& a)
{
    if (a.ndim() == 0)
    {
        return 1;
    }
    if (a.ndim() == 1)
    {
        return 1;
    }
    if (a.ndim() == 2)
    {
        return a.shape(1);
    }
    throw nb::value_error("expected a 1D or 2D array");
}

template <typename T> std::vector<T> copy_as(const AnyArray& a)
{
    std::vector<T> out(a.size());
    if (!out.empty())
    {
        std::memcpy(out.data(), a.data(), out.size() * sizeof(T));
    }
    return out;
}

template <typename T> std::vector<T> copy_permuted_as(const AnyArray& a, std::span<const int> perm)
{
    const size_t cols = perm.size();
    const size_t rows = cols > 0 ? a.size() / cols : 0;
    const T* src = static_cast<const T*>(a.data());
    std::vector<T> out(rows * cols);
    for (size_t r = 0; r < rows; ++r)
    {
        for (size_t c = 0; c < cols; ++c)
        {
            out[r * cols + c] = src[r * cols + static_cast<size_t>(perm[c])];
        }
    }
    return out;
}

template <typename T, typename Variant> struct has_alternative;
template <typename T, typename... Ts>
struct has_alternative<T, std::variant<Ts...>> : std::bool_constant<(std::is_same_v<T, Ts> || ...)>
{
};

// The array's data as the Variant alternative of the same dtype (others are rejected).
template <typename Variant> Variant array_to_variant(const AnyArray& a, std::span<const int> perm = {})
{
    const nb::dlpack::dtype dt = a.dtype();
    Variant result;
    bool matched = false;
    auto try_type = [&]<typename T>() {
        if constexpr (has_alternative<std::vector<T>, Variant>::value)
        {
            if (!matched && dt == nb::dtype<T>())
            {
                result = perm.empty() ? copy_as<T>(a) : copy_permuted_as<T>(a, perm);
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
    {
        throw nb::type_error("unsupported array dtype here (points: float32 / float64, connectivity: int32 / "
                             "int64 / uint32 / uint64, data: any integer, float32 / float64, complex128)");
    }
    return result;
}

CoordsVariant points_from_py(nb::handle obj)
{
    CoercedArray ca = coerce_array(obj, /*allow_float_promote=*/true);
    const AnyArray& a = ca.view;
    if (a.ndim() != 2 || (a.shape(1) != 3 && a.shape(1) != 2))
    {
        throw nb::value_error("points must have shape (n, 3) or (n, 2)");
    }
    if (a.shape(1) == 3)
    {
        return array_to_variant<CoordsVariant>(a);
    }

    // Pad 2D points (n, 2) with z = 0 to (n, 3), preserving float32 / float64.
    const size_t n = a.shape(0);
    if (a.dtype() == nb::dtype<float>())
    {
        const float* src = static_cast<const float*>(a.data());
        std::vector<float> out(n * 3, 0.0f);
        for (size_t i = 0; i < n; ++i)
        {
            out[3 * i + 0] = src[2 * i + 0];
            out[3 * i + 1] = src[2 * i + 1];
        }
        return CoordsVariant{std::move(out)};
    }
    const double* src = static_cast<const double*>(a.data());
    std::vector<double> out(n * 3, 0.0);
    for (size_t i = 0; i < n; ++i)
    {
        out[3 * i + 0] = src[2 * i + 0];
        out[3 * i + 1] = src[2 * i + 1];
    }
    return CoordsVariant{std::move(out)};
}

Field make_field(const std::string& name, nb::handle obj)
{
    CoercedArray ca = coerce_array(obj);
    Field f;
    f.name = name;
    f.num_components = columns_of(ca.view);
    f.data = array_to_variant<DataVariant>(ca.view);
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
    {
        if (key == lower(t.friendly) || key == t.meshio)
        {
            return t.type;
        }
    }
    throw nb::value_error(("unknown element type '" + name + "'").c_str());
}

const char* meshio_name(const ElementType& type)
{
    for (const auto& t : named_types)
    {
        if (t.type == type)
        {
            return t.meshio;
        }
    }
    return "unknown";
}

size_t num_cells(const DynamicMesh::CellBlock& b)
{
    const size_t n = std::visit([](const auto& v) { return v.size(); }, b.connectivity);
    return n / std::max<size_t>(b.element_type.num_linear_nodes, 1);
}

DynamicMesh::CellBlock make_block(const std::string& type, nb::handle conn_obj, const std::string& name,
                                  bool internal_order = false)
{
    CoercedArray ca = coerce_array(conn_obj);
    const AnyArray& connectivity = ca.view;

    DynamicMesh::CellBlock block;
    block.element_type = element_type_from_name(type);
    block.name = name.empty() ? block.element_type.get_friendly_name() + "_block" : name;
    if (connectivity.ndim() > 2)
    {
        throw nb::value_error("connectivity must be 1D or 2D");
    }
    if (connectivity.ndim() == 2 && connectivity.shape(1) != block.element_type.num_linear_nodes)
    {
        throw nb::value_error("connectivity needs one column per cell node");
    }
    if (connectivity.size() % block.element_type.num_linear_nodes != 0)
    {
        throw nb::value_error("connectivity size is not a multiple of the nodes per cell");
    }

    std::span<const int> perm;
    if (!internal_order && needs_vtk_reorder(block.element_type))
    {
        perm = from_vtk_order(block.element_type);
    }
    block.connectivity = array_to_variant<IndexVariant>(connectivity, perm);
    return block;
}

void assign_cells(DynamicMesh& mesh, nb::handle cells_obj)
{
    mesh.cell_blocks.clear();
    if (cells_obj.is_none())
    {
        return;
    }

    if (nb::isinstance<nb::dict>(cells_obj))
    {
        for (auto item : nb::cast<nb::dict>(cells_obj))
        {
            mesh.cell_blocks.push_back(make_block(nb::cast<std::string>(item.first), item.second, ""));
        }
        return;
    }

    for (nb::handle item : cells_obj)
    {
        DynamicMesh::CellBlock* existing = nullptr;
        if (nb::try_cast<DynamicMesh::CellBlock*>(item, existing) && existing)
        {
            mesh.cell_blocks.push_back(*existing);
        }
        else
        {
            auto pair = nb::cast<nb::tuple>(item);
            mesh.cell_blocks.push_back(make_block(nb::cast<std::string>(pair[0]), pair[1], ""));
        }
    }
}

void assign_cell_data_map(DynamicMesh& mesh, nb::handle cd_obj)
{
    if (cd_obj.is_none())
    {
        return;
    }
    nb::object items_fn = cd_obj.attr("items");
    for (nb::handle item : items_fn())
    {
        auto pair = nb::cast<nb::tuple>(item);
        const std::string key = nb::cast<std::string>(pair[0]);
        nb::list arrs(pair[1]);
        if (arrs.size() != mesh.cell_blocks.size())
        {
            throw nb::value_error(("cell_data['" + key + "'] length (" + std::to_string(arrs.size()) +
                                   ") does not match number of cell blocks (" +
                                   std::to_string(mesh.cell_blocks.size()) + ")")
                                      .c_str());
        }
        for (size_t i = 0; i < mesh.cell_blocks.size(); ++i)
        {
            if (arrs[i].is_none())
            {
                mesh.cell_blocks[i].cell_data.erase(key);
            }
            else
            {
                mesh.cell_blocks[i].cell_data[key] = make_field(key, arrs[i]);
            }
        }
    }
}

// Keyword arguments -> IOArgs. bool before int: bool is an int in Python.
io::IOArgs to_ioargs(const nb::kwargs& kwargs, nb::handle file_format = nb::none())
{
    io::IOArgs args;
    if (!file_format.is_none())
    {
        args["file_format"] = nb::cast<std::string>(file_format);
    }
    for (auto item : kwargs)
    {
        const std::string key = nb::cast<std::string>(item.first);
        if (item.second.is_none())
        {
            if (key == "compression")
            {
                args[key] = std::string{};
            }
            continue;
        }
        if (nb::isinstance<bool>(item.second))
        {
            args[key] = nb::cast<bool>(item.second);
        }
        else if (nb::isinstance<int>(item.second))
        {
            args[key] = nb::cast<int>(item.second);
        }
        else if (nb::isinstance<float>(item.second))
        {
            args[key] = nb::cast<double>(item.second);
        }
        else if (nb::isinstance<nb::str>(item.second))
        {
            args[key] = nb::cast<std::string>(item.second);
        }
        else
        {
            throw nb::type_error(("unsupported keyword argument type: " + key).c_str());
        }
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
        {
            keys.push_back(k);
        }
        std::sort(keys.begin(), keys.end());
        return keys;
    }
};

nb::object field_view(nb::handle self, Field& field)
{
    return variant_view(field.data, field.num_components, self, true);
}

// ---------------------------------------------------------------------------
// CellDataMap: live meshio-compatible dict[str, list[ndarray]] view over blocks
// ---------------------------------------------------------------------------

struct CellDataMap
{
    DynamicMesh* mesh = nullptr;

    std::vector<std::string> sorted_keys() const
    {
        std::set<std::string> keys;
        for (const auto& b : mesh->cell_blocks)
        {
            for (const auto& [k, v] : b.cell_data)
            {
                keys.insert(k);
            }
        }
        return {keys.begin(), keys.end()};
    }

    bool contains(const std::string& key) const
    {
        for (const auto& b : mesh->cell_blocks)
        {
            if (b.cell_data.contains(key))
            {
                return true;
            }
        }
        return false;
    }
};

nb::list cell_data_list(nb::handle self, CellDataMap& cd, const std::string& key)
{
    if (!cd.contains(key))
    {
        throw nb::key_error(key.c_str());
    }
    nb::list out;
    for (auto& b : cd.mesh->cell_blocks)
    {
        auto it = b.cell_data.find(key);
        if (it != b.cell_data.end())
        {
            out.append(field_view(self, it->second));
        }
        else
        {
            out.append(nb::none());
        }
    }
    return out;
}

// ---------------------------------------------------------------------------
// StepCellDataMap: live meshio-compatible dict[str, list[ndarray]] over TimeStep::cell_data
// ---------------------------------------------------------------------------

struct StepCellDataMap
{
    std::vector<std::unordered_map<std::string, Field>>* blocks = nullptr;

    std::vector<std::string> sorted_keys() const
    {
        std::set<std::string> keys;
        for (const auto& b : *blocks)
        {
            for (const auto& [k, v] : b)
            {
                keys.insert(k);
            }
        }
        return {keys.begin(), keys.end()};
    }

    bool contains(const std::string& key) const
    {
        for (const auto& b : *blocks)
        {
            if (b.contains(key))
            {
                return true;
            }
        }
        return false;
    }
};

nb::list step_cell_data_list(nb::handle self, StepCellDataMap& cd, const std::string& key)
{
    if (!cd.contains(key))
    {
        throw nb::key_error(key.c_str());
    }
    nb::list out;
    for (auto& b : *cd.blocks)
    {
        auto it = b.find(key);
        if (it != b.end())
        {
            out.append(field_view(self, it->second));
        }
        else
        {
            out.append(nb::none());
        }
    }
    return out;
}

void assign_field_map(std::unordered_map<std::string, Field>& dst, nb::handle mapping)
{
    dst.clear();
    if (mapping.is_none())
    {
        return;
    }
    for (nb::handle item : mapping.attr("items")())
    {
        auto pair = nb::cast<nb::tuple>(item);
        const std::string key = nb::cast<std::string>(pair[0]);
        dst[key] = make_field(key, pair[1]);
    }
}

void assign_step_cell_data(std::vector<std::unordered_map<std::string, Field>>& blocks, nb::handle mapping)
{
    blocks.clear();
    if (mapping.is_none())
    {
        return;
    }
    for (nb::handle item : mapping.attr("items")())
    {
        auto pair = nb::cast<nb::tuple>(item);
        const std::string key = nb::cast<std::string>(pair[0]);
        nb::list arrs(pair[1]);
        if (blocks.empty())
        {
            blocks.resize(arrs.size());
        }
        else if (arrs.size() != blocks.size())
        {
            throw nb::value_error(("cell_data['" + key + "'] length does not match other cell_data entries").c_str());
        }
        for (size_t i = 0; i < arrs.size(); ++i)
        {
            if (!arrs[i].is_none())
            {
                blocks[i][key] = make_field(key, arrs[i]);
            }
        }
    }
}

TimeStep make_time_step(double time, nb::handle point_data, nb::handle cell_data, nb::handle field_data)
{
    TimeStep step;
    step.time = time;
    assign_field_map(step.point_data, point_data);
    assign_step_cell_data(step.cell_data, cell_data);
    assign_field_map(step.field_data, field_data);
    return step;
}

struct PyTimeSeriesReader
{
    std::unique_ptr<io::TimeSeriesReader> inner;

    explicit PyTimeSeriesReader(std::unique_ptr<io::TimeSeriesReader> r) : inner(std::move(r))
    {
    }
};

struct PyTimeSeriesWriter
{
    std::unique_ptr<io::TimeSeriesWriter> inner;

    explicit PyTimeSeriesWriter(std::unique_ptr<io::TimeSeriesWriter> w) : inner(std::move(w))
    {
    }
};

} // namespace

NB_MODULE(mesh_io, m)
{
    namespace doc = mesh_io_doc;
    m.doc() = doc::module;
    mesh_tools::io::register_builtin_formats();

    nb::class_<FieldMap>(m, "FieldMap", doc::FieldMap)
        .def("__len__", [](const FieldMap& f) { return f.map->size(); })
        .def("__bool__", [](const FieldMap& f) { return !f.map->empty(); })
        .def("__contains__", [](const FieldMap& f, const std::string& key) { return f.map->contains(key); })
        .def("__getitem__",
             [](nb::handle self, const std::string& key) {
                 FieldMap& f = nb::cast<FieldMap&>(self);
                 const auto it = f.map->find(key);
                 if (it == f.map->end())
                 {
                     throw nb::key_error(key.c_str());
                 }
                 return field_view(self, it->second);
             }, nb::sig("def __getitem__(self, key: str, /) -> numpy.typing.NDArray[typing.Any]"))
        .def("__setitem__",
             [](FieldMap& f, const std::string& key, nb::handle array) { (*f.map)[key] = make_field(key, array); }, nb::sig("def __setitem__(self, key: str, value: numpy.typing.ArrayLike, /) -> None"))
        .def("__delitem__",
             [](FieldMap& f, const std::string& key) {
                 if (f.map->erase(key) == 0)
                 {
                     throw nb::key_error(key.c_str());
                 }
             }, nb::sig("def __delitem__(self, key: str, /) -> None"))
        .def(
            "get",
            [](nb::handle self, const std::string& key, nb::object default_val) -> nb::object {
                FieldMap& f = nb::cast<FieldMap&>(self);
                const auto it = f.map->find(key);
                if (it == f.map->end())
                {
                    return default_val;
                }
                return field_view(self, it->second);
            },
            nb::arg("key"), nb::arg("default") = nb::none(), nb::sig("def get(self, key: str, default: typing.Any = None) -> numpy.typing.NDArray[typing.Any] | typing.Any"), doc::map_get)
        .def("keys", [](const FieldMap& f) { return f.sorted_keys(); }, nb::sig("def keys(self) -> list[str]"), "The names, sorted.")
        .def("values",
             [](nb::handle self) {
                 FieldMap& f = nb::cast<FieldMap&>(self);
                 nb::list vals;
                 for (const auto& k : f.sorted_keys())
                 {
                     vals.append(field_view(self, f.map->at(k)));
                 }
                 return vals;
             }, nb::sig("def values(self) -> list[numpy.typing.NDArray[typing.Any]]"), "The arrays, in the order of keys().")
        .def("__iter__",
             [](const FieldMap& f) {
                 nb::list keys;
                 for (const auto& k : f.sorted_keys())
                 {
                     keys.append(k);
                 }
                 return nb::iter(keys);
             }, nb::sig("def __iter__(self) -> collections.abc.Iterator[str]"))
        .def("items",
             [](nb::handle self) {
                 FieldMap& f = nb::cast<FieldMap&>(self);
                 nb::list items;
                 for (const auto& k : f.sorted_keys())
                 {
                     items.append(nb::make_tuple(k, field_view(self, f.map->at(k))));
                 }
                 return items;
             }, nb::sig("def items(self) -> list[tuple[str, numpy.typing.NDArray[typing.Any]]]"), "(name, array) pairs, in the order of keys().")
        .def("update",
             [](FieldMap& f, nb::handle other) {
                 for (nb::handle item : other.attr("items")())
                 {
                     auto pair = nb::cast<nb::tuple>(item);
                     const std::string key = nb::cast<std::string>(pair[0]);
                     (*f.map)[key] = make_field(key, pair[1]);
                 }
             }, nb::sig("def update(self, other: typing.Mapping[str, numpy.typing.ArrayLike], /) -> None"), doc::map_update)
        .def("clear", [](FieldMap& f) { f.map->clear(); }, nb::sig("def clear(self) -> None"), doc::map_clear)
        .def("to_dict",
             [](nb::handle self) {
                 FieldMap& f = nb::cast<FieldMap&>(self);
                 nb::dict d;
                 for (const auto& k : f.sorted_keys())
                 {
                     d[k.c_str()] = field_view(self, f.map->at(k));
                 }
                 return d;
             }, nb::sig("def to_dict(self) -> dict[str, numpy.typing.NDArray[typing.Any]]"), doc::map_to_dict)
        .def("__repr__", [](const FieldMap& f) {
            std::string s = "FieldMap(";
            for (const auto& k : f.sorted_keys())
            {
                s += (s.size() > 9 ? ", " : "") + k + ": " + std::to_string(f.map->at(k).num_components) + " comp.";
            }
            return s + ")";
        });

    nb::class_<CellDataMap>(m, "CellDataMap", doc::CellDataMap)
        .def("__len__", [](const CellDataMap& cd) { return cd.sorted_keys().size(); })
        .def("__bool__", [](const CellDataMap& cd) { return !cd.sorted_keys().empty(); })
        .def("__contains__", [](const CellDataMap& cd, const std::string& key) { return cd.contains(key); })
        .def("__getitem__",
             [](nb::handle self, const std::string& key) {
                 return cell_data_list(self, nb::cast<CellDataMap&>(self), key);
             }, nb::sig("def __getitem__(self, key: str, /) -> list[numpy.typing.NDArray[typing.Any] | None]"))
        .def("__setitem__",
             [](CellDataMap& cd, const std::string& key, nb::handle seq) {
                 nb::list arrs(seq);
                 if (arrs.size() != cd.mesh->cell_blocks.size())
                 {
                     throw nb::value_error(
                         ("cell_data['" + key + "'] length does not match number of cell blocks").c_str());
                 }
                 for (size_t i = 0; i < cd.mesh->cell_blocks.size(); ++i)
                 {
                     if (arrs[i].is_none())
                     {
                         cd.mesh->cell_blocks[i].cell_data.erase(key);
                     }
                     else
                     {
                         cd.mesh->cell_blocks[i].cell_data[key] = make_field(key, arrs[i]);
                     }
                 }
             }, nb::sig("def __setitem__(self, key: str, value: typing.Sequence[numpy.typing.ArrayLike | None], /) -> None"))
        .def("__delitem__",
             [](CellDataMap& cd, const std::string& key) {
                 if (!cd.contains(key))
                 {
                     throw nb::key_error(key.c_str());
                 }
                 for (auto& b : cd.mesh->cell_blocks)
                 {
                     b.cell_data.erase(key);
                 }
             }, nb::sig("def __delitem__(self, key: str, /) -> None"))
        .def(
            "get",
            [](nb::handle self, const std::string& key, nb::object default_val) -> nb::object {
                CellDataMap& cd = nb::cast<CellDataMap&>(self);
                if (!cd.contains(key))
                {
                    return default_val;
                }
                return cell_data_list(self, cd, key);
            },
            nb::arg("key"), nb::arg("default") = nb::none(), nb::sig("def get(self, key: str, default: typing.Any = None) -> list[numpy.typing.NDArray[typing.Any] | None] | typing.Any"), doc::map_get)
        .def("keys", [](const CellDataMap& cd) { return cd.sorted_keys(); }, nb::sig("def keys(self) -> list[str]"), "The names, sorted.")
        .def("values",
             [](nb::handle self) {
                 CellDataMap& cd = nb::cast<CellDataMap&>(self);
                 nb::list vals;
                 for (const auto& k : cd.sorted_keys())
                 {
                     vals.append(cell_data_list(self, cd, k));
                 }
                 return vals;
             }, nb::sig("def values(self) -> list[list[numpy.typing.NDArray[typing.Any] | None]]"), "The arrays, in the order of keys().")
        .def("__iter__",
             [](const CellDataMap& cd) {
                 nb::list keys;
                 for (const auto& k : cd.sorted_keys())
                 {
                     keys.append(k);
                 }
                 return nb::iter(keys);
             }, nb::sig("def __iter__(self) -> collections.abc.Iterator[str]"))
        .def("items",
             [](nb::handle self) {
                 CellDataMap& cd = nb::cast<CellDataMap&>(self);
                 nb::list items;
                 for (const auto& k : cd.sorted_keys())
                 {
                     items.append(nb::make_tuple(k, cell_data_list(self, cd, k)));
                 }
                 return items;
             }, nb::sig("def items(self) -> list[tuple[str, list[numpy.typing.NDArray[typing.Any] | None]]]"), "(name, array) pairs, in the order of keys().")
        .def("to_dict",
             [](nb::handle self) {
                 CellDataMap& cd = nb::cast<CellDataMap&>(self);
                 nb::dict d;
                 for (const auto& k : cd.sorted_keys())
                 {
                     d[k.c_str()] = cell_data_list(self, cd, k);
                 }
                 return d;
             }, nb::sig("def to_dict(self) -> dict[str, list[numpy.typing.NDArray[typing.Any] | None]]"), doc::map_to_dict)
        .def("__repr__", [](const CellDataMap& cd) {
            std::string s = "CellDataMap(";
            for (const auto& k : cd.sorted_keys())
            {
                s += (s.size() > 12 ? ", " : "") + k;
            }
            return s + ")";
        });

    nb::class_<DynamicMesh::CellBlock>(m, "CellBlock", doc::CellBlock)
        .def(
            "__init__",
            [](DynamicMesh::CellBlock* self, const std::string& cell_type, nb::handle data, const std::string& name) {
                new (self) DynamicMesh::CellBlock(make_block(cell_type, data, name, /*internal_order=*/false));
            },
            nb::arg("cell_type"), nb::arg("data"), nb::arg("name") = "",
            nb::sig("def __init__(self, cell_type: str, data: " MIO_ARRAY ", name: str = '') -> None"), doc::CellBlock_init)
        .def_rw("name", &DynamicMesh::CellBlock::name, doc::CellBlock_name)
        .def_prop_ro(
            "type", [](const DynamicMesh::CellBlock& b) { return std::string(meshio_name(b.element_type)); },
            doc::CellBlock_type)
        .def_prop_ro(
            "element_type", [](const DynamicMesh::CellBlock& b) { return b.element_type.get_friendly_name(); },
            doc::CellBlock_element_type)
        .def_prop_ro("meshio_type",
                     [](const DynamicMesh::CellBlock& b) { return std::string(meshio_name(b.element_type)); },
                     doc::CellBlock_meshio_type)
        .def_prop_ro(
            "dim", [](const DynamicMesh::CellBlock& b) { return int(b.element_type.dim); }, doc::CellBlock_dim)
        .def_prop_ro("nodes_per_cell",
                     [](const DynamicMesh::CellBlock& b) { return int(b.element_type.num_linear_nodes); },
                     doc::CellBlock_nodes_per_cell)
        .def_prop_ro(
            "num_cells", [](const DynamicMesh::CellBlock& b) { return num_cells(b); }, doc::CellBlock_num_cells)
        .def("__len__", [](const DynamicMesh::CellBlock& b) { return num_cells(b); })
        .def_prop_rw(
            "data",
            [](nb::handle self) { return vtk_order_connectivity(nb::cast<DynamicMesh::CellBlock&>(self), self); },
            [](DynamicMesh::CellBlock& b, nb::handle a) {
                auto next = make_block(b.element_type.get_friendly_name(), a, b.name, /*internal_order=*/false);
                next.cell_data = std::move(b.cell_data);
                b = std::move(next);
            },
            nb::for_getter(nb::sig("def data(self, /) -> " MIO_CONN)),
            nb::for_setter(nb::sig("def data(self, value: " MIO_ARRAY ", /) -> None")), doc::CellBlock_data)
        .def_prop_rw(
            "connectivity",
            [](nb::handle self) {
                auto& b = nb::cast<DynamicMesh::CellBlock&>(self);
                return variant_view(b.connectivity, b.element_type.num_linear_nodes, self, false);
            },
            [](DynamicMesh::CellBlock& b, nb::handle a) {
                auto next = make_block(b.element_type.get_friendly_name(), a, b.name, /*internal_order=*/true);
                next.cell_data = std::move(b.cell_data);
                b = std::move(next);
            },
            nb::for_getter(nb::sig("def connectivity(self, /) -> " MIO_CONN)),
            nb::for_setter(nb::sig("def connectivity(self, value: " MIO_ARRAY ", /) -> None")),
            doc::CellBlock_connectivity)
        .def_prop_ro(
            "cell_data", [](DynamicMesh::CellBlock& b) { return FieldMap{&b.cell_data}; }, nb::keep_alive<0, 1>(),
            doc::CellBlock_cell_data)
        .def("__repr__", [](const DynamicMesh::CellBlock& b) {
            return "CellBlock('" + b.name + "', " + b.element_type.get_friendly_name() + ", " +
                   std::to_string(num_cells(b)) + " cells)";
        });

    nb::class_<DynamicMesh>(m, "Mesh", doc::Mesh)
        .def(nb::init<>(), "An empty mesh.")
        .def(
            "__init__",
            [](DynamicMesh* self, nb::handle points, nb::object cells, nb::object point_data, nb::object cell_data,
               nb::object field_data) {
                DynamicMesh tmp;
                tmp.points = points_from_py(points);
                assign_cells(tmp, cells);
                if (!point_data.is_none())
                {
                    assign_field_map(tmp.point_data, point_data);
                }
                if (!cell_data.is_none())
                {
                    assign_cell_data_map(tmp, cell_data);
                }
                if (!field_data.is_none())
                {
                    assign_field_map(tmp.field_data, field_data);
                }
                new (self) DynamicMesh(std::move(tmp));
            },
            nb::arg("points"), nb::arg("cells") = nb::none(), nb::arg("point_data") = nb::none(),
            nb::arg("cell_data") = nb::none(), nb::arg("field_data") = nb::none(),
            nb::sig("def __init__(self, points: " MIO_ARRAY ", cells: " MIO_CELLS " | None = None, point_data: " MIO_FIELDS
                    " | None = None, cell_data: " MIO_CELL_FIELDS " | None = None, field_data: " MIO_FIELDS
                    " | None = None) -> None"),
            doc::Mesh_init)
        .def_prop_rw(
            "points", [](nb::handle self) { return variant_view(nb::cast<DynamicMesh&>(self).points, 3, self, false); },
            [](DynamicMesh& mesh, nb::handle a) { mesh.points = points_from_py(a); },
            nb::for_getter(nb::sig("def points(self, /) -> " MIO_POINTS)),
            nb::for_setter(nb::sig("def points(self, value: " MIO_ARRAY ", /) -> None")), doc::Mesh_points)
        .def_prop_ro(
            "num_points",
            [](const DynamicMesh& mesh) { return std::visit([](const auto& v) { return v.size() / 3; }, mesh.points); },
            doc::Mesh_num_points)
        .def_prop_rw(
            "cells",
            [](nb::handle self) {
                auto& mesh = nb::cast<DynamicMesh&>(self);
                nb::list blocks;
                for (auto& b : mesh.cell_blocks)
                {
                    blocks.append(nb::cast(&b, nb::rv_policy::reference_internal, self));
                }
                return blocks;
            },
            [](DynamicMesh& mesh, nb::handle cells) { assign_cells(mesh, cells); },
            nb::for_getter(nb::sig("def cells(self, /) -> list[CellBlock]")),
            nb::for_setter(nb::sig("def cells(self, value: " MIO_CELLS ", /) -> None")), doc::Mesh_cells)
        .def_prop_ro(
            "cell_blocks",
            [](nb::handle self) {
                auto& mesh = nb::cast<DynamicMesh&>(self);
                nb::list blocks;
                for (auto& b : mesh.cell_blocks)
                {
                    blocks.append(nb::cast(&b, nb::rv_policy::reference_internal, self));
                }
                return blocks;
            },
            nb::for_getter(nb::sig("def cell_blocks(self, /) -> list[CellBlock]")), doc::Mesh_cell_blocks)
        .def_prop_ro(
            "cells_dict",
            [](nb::handle self) {
                auto& mesh = nb::cast<DynamicMesh&>(self);
                nb::module_ np = np_module();
                std::unordered_map<std::string, nb::list> grouped;
                std::vector<std::string> order;
                for (auto& b : mesh.cell_blocks)
                {
                    std::string key(meshio_name(b.element_type));
                    if (!grouped.contains(key))
                    {
                        order.push_back(key);
                    }
                    grouped[key].append(vtk_order_connectivity(b, self));
                }
                nb::dict out;
                for (const auto& k : order)
                {
                    nb::list& lst = grouped[k];
                    out[k.c_str()] = lst.size() == 1 ? nb::object(lst[0]) : np.attr("concatenate")(lst);
                }
                return out;
            },
            nb::for_getter(nb::sig("def cells_dict(self, /) -> dict[str, " MIO_CONN "]")), doc::Mesh_cells_dict)
        .def(
            "get_cells_type",
            [](nb::handle self, const std::string& cell_type) -> nb::object {
                auto& mesh = nb::cast<DynamicMesh&>(self);
                const ElementType want = element_type_from_name(cell_type);
                nb::list parts;
                for (auto& b : mesh.cell_blocks)
                {
                    if (b.element_type == want)
                    {
                        parts.append(vtk_order_connectivity(b, self));
                    }
                }
                if (parts.size() == 0)
                {
                    return np_module().attr("empty")(nb::make_tuple(0, int(want.num_linear_nodes)),
                                                     nb::arg("dtype") = np_module().attr("int64"));
                }
                if (parts.size() == 1)
                {
                    return nb::object(parts[0]);
                }
                return np_module().attr("concatenate")(parts);
            },
            nb::arg("cell_type"), nb::sig("def get_cells_type(self, cell_type: str) -> " MIO_CONN), doc::Mesh_get_cells_type)
        .def(
            "get_cell_data",
            [](nb::handle self, const std::string& name, const std::string& cell_type) -> nb::object {
                auto& mesh = nb::cast<DynamicMesh&>(self);
                const ElementType want = element_type_from_name(cell_type);
                nb::list parts;
                for (auto& b : mesh.cell_blocks)
                {
                    if (b.element_type == want)
                    {
                        auto it = b.cell_data.find(name);
                        if (it == b.cell_data.end())
                        {
                            throw nb::key_error(name.c_str());
                        }
                        parts.append(field_view(self, it->second));
                    }
                }
                if (parts.size() == 0)
                {
                    throw nb::key_error(name.c_str());
                }
                if (parts.size() == 1)
                {
                    return nb::object(parts[0]);
                }
                return np_module().attr("concatenate")(parts);
            },
            nb::arg("name"), nb::arg("cell_type"),
            nb::sig("def get_cell_data(self, name: str, cell_type: str) -> " MIO_NDARRAY), doc::Mesh_get_cell_data)
        .def(
            "add_cells",
            [](DynamicMesh& mesh, const std::string& type, nb::handle connectivity, const std::string& name,
               bool internal_order) {
                mesh.cell_blocks.push_back(make_block(type, connectivity, name, internal_order));
            },
            nb::arg("type"), nb::arg("connectivity"), nb::arg("name") = "", nb::arg("internal_order") = false,
            nb::sig("def add_cells(self, type: str, connectivity: " MIO_ARRAY
                    ", name: str = '', internal_order: bool = False) -> None"),
            doc::Mesh_add_cells)
        .def("remove_cell_block",
             [](DynamicMesh& mesh, size_t index) {
                 if (index >= mesh.cell_blocks.size())
                 {
                     throw nb::index_error();
                 }
                 mesh.cell_blocks.erase(mesh.cell_blocks.begin() + std::ptrdiff_t(index));
             },
             nb::arg("index"), doc::Mesh_remove_cell_block)
        .def_prop_rw(
            "point_data", [](DynamicMesh& mesh) { return FieldMap{&mesh.point_data}; },
            [](DynamicMesh& mesh, nb::handle mapping) {
                mesh.point_data.clear();
                if (!mapping.is_none())
                {
                    for (nb::handle item : mapping.attr("items")())
                    {
                        auto pair = nb::cast<nb::tuple>(item);
                        const std::string key = nb::cast<std::string>(pair[0]);
                        mesh.point_data[key] = make_field(key, pair[1]);
                    }
                }
            },
            nb::keep_alive<0, 1>(), nb::for_setter(nb::sig("def point_data(self, value: " MIO_FIELDS " | None, /) -> None")),
            doc::Mesh_point_data)
        .def_prop_rw(
            "cell_data", [](DynamicMesh& mesh) { return CellDataMap{&mesh}; },
            [](DynamicMesh& mesh, nb::handle mapping) {
                for (auto& b : mesh.cell_blocks)
                {
                    b.cell_data.clear();
                }
                assign_cell_data_map(mesh, mapping);
            },
            nb::keep_alive<0, 1>(), nb::for_setter(nb::sig("def cell_data(self, value: " MIO_CELL_FIELDS " | None, /) -> None")),
            doc::Mesh_cell_data)
        .def_prop_ro(
            "cell_data_dict",
            [](nb::handle self) {
                auto& mesh = nb::cast<DynamicMesh&>(self);
                CellDataMap cd{&mesh};
                nb::module_ np = np_module();
                nb::dict out;
                for (const auto& name : cd.sorted_keys())
                {
                    std::unordered_map<std::string, nb::list> grouped;
                    std::vector<std::string> order;
                    for (auto& b : mesh.cell_blocks)
                    {
                        auto it = b.cell_data.find(name);
                        if (it == b.cell_data.end())
                        {
                            continue;
                        }
                        std::string ctype(meshio_name(b.element_type));
                        if (!grouped.contains(ctype))
                        {
                            order.push_back(ctype);
                        }
                        grouped[ctype].append(field_view(self, it->second));
                    }
                    nb::dict sub;
                    for (const auto& ctype : order)
                    {
                        nb::list& lst = grouped[ctype];
                        sub[ctype.c_str()] = lst.size() == 1 ? nb::object(lst[0]) : np.attr("concatenate")(lst);
                    }
                    out[name.c_str()] = sub;
                }
                return out;
            },
            nb::for_getter(nb::sig("def cell_data_dict(self, /) -> dict[str, dict[str, " MIO_NDARRAY "]]")),
            doc::Mesh_cell_data_dict)
        .def_prop_rw(
            "field_data", [](DynamicMesh& mesh) { return FieldMap{&mesh.field_data}; },
            [](DynamicMesh& mesh, nb::handle mapping) {
                mesh.field_data.clear();
                if (!mapping.is_none())
                {
                    for (nb::handle item : mapping.attr("items")())
                    {
                        auto pair = nb::cast<nb::tuple>(item);
                        const std::string key = nb::cast<std::string>(pair[0]);
                        mesh.field_data[key] = make_field(key, pair[1]);
                    }
                }
            },
            nb::keep_alive<0, 1>(), nb::for_setter(nb::sig("def field_data(self, value: " MIO_FIELDS " | None, /) -> None")),
            doc::Mesh_field_data)
        .def("copy", [](const DynamicMesh& mesh) { return DynamicMesh(mesh); }, doc::Mesh_copy)
        .def("merge_complex", &DynamicMesh::merge_complex, doc::Mesh_merge_complex)
        .def("__str__", [](const DynamicMesh& mesh) { return std::format("{}", mesh); })
        .def("__repr__", [](const DynamicMesh& mesh) { return std::format("{}", mesh); })
        .def(
            "write",
            [](const DynamicMesh& self, nb::handle filepath, nb::object file_format, nb::kwargs kwargs) {
                const std::string path = to_filepath(filepath);
                const io::IOArgs args = to_ioargs(kwargs, file_format);
                nb::gil_scoped_release release;
                io::write(self, path, args);
            },
            nb::arg("filepath"), nb::arg("file_format") = nb::none(), nb::arg("kwargs"),
            nb::sig("def write(self, filepath: " MIO_PATH ", file_format: str | None = None, " MIO_OPTS ") -> None"),
            doc::Mesh_write);

    m.def(
        "to_vtk_order",
        [](const std::string& cell_type) {
            auto perm = to_vtk_order(element_type_from_name(cell_type));
            return std::vector<int>(perm.begin(), perm.end());
        },
        nb::arg("cell_type"), doc::to_vtk_order);

    m.def(
        "read",
        [](nb::handle filepath, nb::object file_format, nb::kwargs kwargs) {
            const std::string path = to_filepath(filepath);
            const io::IOArgs args = to_ioargs(kwargs, file_format);
            nb::gil_scoped_release release;
            return io::read(path, args);
        },
        nb::arg("filepath"), nb::arg("file_format") = nb::none(), nb::arg("kwargs"),
        nb::sig("def read(filepath: " MIO_PATH ", file_format: str | None = None, " MIO_OPTS ") -> Mesh"), doc::read);

    m.def(
        "write",
        [](nb::handle first, nb::handle second, nb::object file_format, nb::kwargs kwargs) {
            const DynamicMesh* mesh_ptr = nullptr;
            std::string path;
            if (nb::try_cast<const DynamicMesh*>(second, mesh_ptr) && mesh_ptr)
            {
                // meshio signature: write(filename, mesh, file_format=None, **kwargs)
                path = to_filepath(first);
            }
            else if (nb::try_cast<const DynamicMesh*>(first, mesh_ptr) && mesh_ptr)
            {
                // mesh_io legacy signature: write(mesh, filename, file_format=None, **kwargs)
                path = to_filepath(second);
            }
            else
            {
                throw nb::type_error("write() expects (filename, mesh, ...) or (mesh, filename, ...)");
            }
            const io::IOArgs args = to_ioargs(kwargs, file_format);
            nb::gil_scoped_release release;
            io::write(*mesh_ptr, path, args);
        },
        nb::arg("filename"), nb::arg("mesh"), nb::arg("file_format") = nb::none(), nb::arg("kwargs"),
        nb::sig("def write(filename: " MIO_PATH " | Mesh, mesh: Mesh | " MIO_PATH ", file_format: str | None = None, " MIO_OPTS
                ") -> None"),
        doc::write);

    m.def(
        "write_points_cells",
        [](nb::handle filename, nb::handle points, nb::object cells, nb::object point_data, nb::object cell_data,
           nb::object field_data, nb::object file_format, nb::kwargs kwargs) {
            DynamicMesh mesh;
            mesh.points = points_from_py(points);
            assign_cells(mesh, cells);
            if (!point_data.is_none())
            {
                assign_field_map(mesh.point_data, point_data);
            }
            if (!cell_data.is_none())
            {
                assign_cell_data_map(mesh, cell_data);
            }
            if (!field_data.is_none())
            {
                assign_field_map(mesh.field_data, field_data);
            }
            const std::string path = to_filepath(filename);
            const io::IOArgs args = to_ioargs(kwargs, file_format);
            nb::gil_scoped_release release;
            io::write(mesh, path, args);
        },
        nb::arg("filename"), nb::arg("points"), nb::arg("cells"), nb::arg("point_data") = nb::none(),
        nb::arg("cell_data") = nb::none(), nb::arg("field_data") = nb::none(), nb::arg("file_format") = nb::none(),
        nb::arg("kwargs"),
        nb::sig("def write_points_cells(filename: " MIO_PATH ", points: " MIO_ARRAY ", cells: " MIO_CELLS
                ", point_data: " MIO_FIELDS " | None = None, cell_data: " MIO_CELL_FIELDS " | None = None, field_data: " MIO_FIELDS
                " | None = None, file_format: str | None = None, " MIO_OPTS ") -> None"),
        doc::write_points_cells);

    // -----------------------------------------------------------------------
    // Time-series API (in-memory TimeSeries + streaming Reader / Writer)
    // -----------------------------------------------------------------------

    nb::class_<StepCellDataMap>(m, "StepCellDataMap", doc::StepCellDataMap)
        .def("__len__", [](const StepCellDataMap& cd) { return cd.sorted_keys().size(); })
        .def("__bool__", [](const StepCellDataMap& cd) { return !cd.sorted_keys().empty(); })
        .def("__contains__", [](const StepCellDataMap& cd, const std::string& key) { return cd.contains(key); })
        .def("__getitem__",
             [](nb::handle self, const std::string& key) {
                 return step_cell_data_list(self, nb::cast<StepCellDataMap&>(self), key);
             }, nb::sig("def __getitem__(self, key: str, /) -> list[numpy.typing.NDArray[typing.Any] | None]"))
        .def("__setitem__",
             [](StepCellDataMap& cd, const std::string& key, nb::handle seq) {
                 nb::list arrs(seq);
                 if (cd.blocks->empty())
                 {
                     cd.blocks->resize(arrs.size());
                 }
                 else if (arrs.size() != cd.blocks->size())
                 {
                     throw nb::value_error("cell_data list length does not match number of cell blocks");
                 }
                 for (size_t i = 0; i < arrs.size(); ++i)
                 {
                     if (!arrs[i].is_none())
                     {
                         (*cd.blocks)[i][key] = make_field(key, arrs[i]);
                     }
                 }
             }, nb::sig("def __setitem__(self, key: str, value: typing.Sequence[numpy.typing.ArrayLike | None], /) -> None"))
        .def("__delitem__",
             [](StepCellDataMap& cd, const std::string& key) {
                 if (!cd.contains(key))
                 {
                     throw nb::key_error(key.c_str());
                 }
                 for (auto& b : *cd.blocks)
                 {
                     b.erase(key);
                 }
             }, nb::sig("def __delitem__(self, key: str, /) -> None"))
        .def(
            "get",
            [](nb::handle self, const std::string& key, nb::object default_val) -> nb::object {
                StepCellDataMap& cd = nb::cast<StepCellDataMap&>(self);
                if (!cd.contains(key))
                {
                    return default_val;
                }
                return step_cell_data_list(self, cd, key);
            },
            nb::arg("key"), nb::arg("default") = nb::none(), nb::sig("def get(self, key: str, default: typing.Any = None) -> list[numpy.typing.NDArray[typing.Any] | None] | typing.Any"), doc::map_get)
        .def("keys", [](const StepCellDataMap& cd) { return cd.sorted_keys(); }, nb::sig("def keys(self) -> list[str]"), "The names, sorted.")
        .def("values",
             [](nb::handle self) {
                 StepCellDataMap& cd = nb::cast<StepCellDataMap&>(self);
                 nb::list vals;
                 for (const auto& k : cd.sorted_keys())
                 {
                     vals.append(step_cell_data_list(self, cd, k));
                 }
                 return vals;
             }, nb::sig("def values(self) -> list[list[numpy.typing.NDArray[typing.Any] | None]]"), "The arrays, in the order of keys().")
        .def("__iter__",
             [](const StepCellDataMap& cd) {
                 nb::list keys;
                 for (const auto& k : cd.sorted_keys())
                 {
                     keys.append(k);
                 }
                 return nb::iter(keys);
             }, nb::sig("def __iter__(self) -> collections.abc.Iterator[str]"))
        .def("items",
             [](nb::handle self) {
                 StepCellDataMap& cd = nb::cast<StepCellDataMap&>(self);
                 nb::list items;
                 for (const auto& k : cd.sorted_keys())
                 {
                     items.append(nb::make_tuple(k, step_cell_data_list(self, cd, k)));
                 }
                 return items;
             }, nb::sig("def items(self) -> list[tuple[str, list[numpy.typing.NDArray[typing.Any] | None]]]"), "(name, array) pairs, in the order of keys().")
        .def("to_dict",
             [](nb::handle self) {
                 StepCellDataMap& cd = nb::cast<StepCellDataMap&>(self);
                 nb::dict d;
                 for (const auto& k : cd.sorted_keys())
                 {
                     d[k.c_str()] = step_cell_data_list(self, cd, k);
                 }
                 return d;
             }, nb::sig("def to_dict(self) -> dict[str, list[numpy.typing.NDArray[typing.Any] | None]]"), doc::map_to_dict)
        .def("__repr__", [](const StepCellDataMap& cd) {
            std::string s = "StepCellDataMap(";
            for (const auto& k : cd.sorted_keys())
            {
                s += (s.size() > 16 ? ", " : "") + k;
            }
            return s + ")";
        });

    nb::class_<TimeStep>(m, "TimeStep", doc::TimeStep)
        .def(nb::init<>(), "An empty step at time 0.")
        .def(
            "__init__",
            [](TimeStep* self, double time, nb::object point_data, nb::object cell_data, nb::object field_data) {
                new (self) TimeStep(make_time_step(time, point_data, cell_data, field_data));
            },
            nb::arg("time"), nb::arg("point_data") = nb::none(), nb::arg("cell_data") = nb::none(),
            nb::arg("field_data") = nb::none(),
            nb::sig("def __init__(self, time: float, point_data: " MIO_FIELDS " | None = None, cell_data: " MIO_CELL_FIELDS
                    " | None = None, field_data: " MIO_FIELDS " | None = None) -> None"),
            doc::TimeStep_init)
        .def_rw("time", &TimeStep::time, doc::TimeStep_time)
        .def_prop_rw(
            "point_data", [](TimeStep& s) { return FieldMap{&s.point_data}; },
            [](TimeStep& s, nb::handle m) { assign_field_map(s.point_data, m); }, nb::keep_alive<0, 1>(),
            nb::for_setter(nb::sig("def point_data(self, value: " MIO_FIELDS ", /) -> None")), "Point fields of the step.")
        .def_prop_rw(
            "cell_data", [](TimeStep& s) { return StepCellDataMap{&s.cell_data}; },
            [](TimeStep& s, nb::handle m) { assign_step_cell_data(s.cell_data, m); }, nb::keep_alive<0, 1>(),
            nb::for_setter(nb::sig("def cell_data(self, value: " MIO_CELL_FIELDS ", /) -> None")),
            "Cell fields of the step: name -> one array per cell block.")
        .def_prop_rw(
            "field_data", [](TimeStep& s) { return FieldMap{&s.field_data}; },
            [](TimeStep& s, nb::handle m) { assign_field_map(s.field_data, m); }, nb::keep_alive<0, 1>(),
            nb::for_setter(nb::sig("def field_data(self, value: " MIO_FIELDS ", /) -> None")), "Field data of the step.")
        .def("merge_complex", &TimeStep::merge_complex, doc::TimeStep_merge_complex)
        .def("__repr__", [](const TimeStep& s) {
            return std::format("TimeStep(time={}, point_data={}, field_data={})", s.time, s.point_data.size(),
                               s.field_data.size());
        });

    nb::class_<DynamicTimeSeries>(m, "TimeSeries", doc::TimeSeries)
        .def(nb::init<>(), "An empty series.")
        .def(
            "__init__",
            [](DynamicTimeSeries* self, const DynamicMesh& mesh, nb::object steps) {
                DynamicTimeSeries tmp;
                tmp.mesh = mesh;
                if (!steps.is_none())
                {
                    for (nb::handle item : steps)
                    {
                        tmp.steps.push_back(nb::cast<const TimeStep&>(item));
                    }
                }
                new (self) DynamicTimeSeries(std::move(tmp));
            },
            nb::arg("mesh"), nb::arg("steps") = nb::none(),
            nb::sig("def __init__(self, mesh: Mesh, steps: typing.Sequence[TimeStep] | None = None) -> None"),
            doc::TimeSeries_init)
        .def_rw("mesh", &DynamicTimeSeries::mesh, doc::TimeSeries_mesh)
        .def_prop_ro("steps",
                     [](nb::handle self) {
                         auto& ts = nb::cast<DynamicTimeSeries&>(self);
                         nb::list out;
                         for (auto& s : ts.steps)
                         {
                             out.append(nb::cast(&s, nb::rv_policy::reference_internal, self));
                         }
                         return out;
                     },
                     nb::for_getter(nb::sig("def steps(self, /) -> list[TimeStep]")), doc::TimeSeries_steps)
        .def_prop_ro("num_steps", &DynamicTimeSeries::num_steps, doc::TimeSeries_num_steps)
        .def("__len__", &DynamicTimeSeries::num_steps)
        .def_prop_ro("times", &DynamicTimeSeries::times, doc::TimeSeries_times)
        .def(
            "add_step",
            [](DynamicTimeSeries& ts, double time, nb::object point_data, nb::object cell_data, nb::object field_data) {
                ts.steps.push_back(make_time_step(time, point_data, cell_data, field_data));
            },
            nb::arg("time"), nb::arg("point_data") = nb::none(), nb::arg("cell_data") = nb::none(),
            nb::arg("field_data") = nb::none(),
            nb::sig("def add_step(self, time: float, point_data: " MIO_FIELDS " | None = None, cell_data: " MIO_CELL_FIELDS
                    " | None = None, field_data: " MIO_FIELDS " | None = None) -> None"),
            doc::TimeSeries_add_step)
        .def(
            "apply_step", [](DynamicTimeSeries& ts, size_t index) { ts.apply_step(index); }, nb::arg("index"),
            doc::TimeSeries_apply_step)
        .def("merge_complex", &DynamicTimeSeries::merge_complex, doc::TimeSeries_merge_complex)
        .def(
            "write",
            [](const DynamicTimeSeries& ts, nb::handle filepath, nb::object file_format, nb::kwargs kwargs) {
                io::write_time_series(ts, to_filepath(filepath), to_ioargs(kwargs, file_format));
            },
            nb::arg("filepath"), nb::arg("file_format") = nb::none(), nb::arg("kwargs"),
            nb::sig("def write(self, filepath: " MIO_PATH ", file_format: str | None = None, " MIO_OPTS ") -> None"),
            doc::TimeSeries_write)
        .def("__repr__", [](const DynamicTimeSeries& ts) {
            return std::format("TimeSeries(num_steps={}, blocks={})", ts.num_steps(), ts.mesh.cell_blocks.size());
        });

    nb::class_<PyTimeSeriesReader>(m, "TimeSeriesReader", doc::TimeSeriesReader)
        .def(
            "__init__",
            [](PyTimeSeriesReader* self, nb::handle filepath, nb::object file_format, nb::kwargs kwargs) {
                new (self) PyTimeSeriesReader(
                    io::open_time_series_reader(to_filepath(filepath), to_ioargs(kwargs, file_format)));
            },
            nb::arg("filepath"), nb::arg("file_format") = nb::none(), nb::arg("kwargs"),
            nb::sig("def __init__(self, filepath: " MIO_PATH ", file_format: str | None = None, " MIO_OPTS ") -> None"),
            doc::TimeSeriesReader_init)
        .def("__enter__", [](nb::handle self) { return nb::borrow(self); }, nb::sig("def __enter__(self) -> TimeSeriesReader"))
        .def(
            "__exit__", [](PyTimeSeriesReader& r, nb::object, nb::object, nb::object) { r.inner->close(); },
            nb::arg().none(), nb::arg().none(), nb::arg().none(),
            nb::sig("def __exit__(self, exc_type: object, exc_value: object, traceback: object, /) -> None"))
        .def("close", [](PyTimeSeriesReader& r) { r.inner->close(); }, doc::reader_close)
        .def_prop_ro(
            "num_steps", [](const PyTimeSeriesReader& r) { return r.inner->num_steps(); }, doc::TimeSeriesReader_num_steps)
        .def("__len__", [](const PyTimeSeriesReader& r) { return r.inner->num_steps(); })
        .def_prop_ro(
            "times", [](const PyTimeSeriesReader& r) { return r.inner->times(); }, doc::TimeSeriesReader_times)
        .def(
            "read_mesh", [](const PyTimeSeriesReader& r) { return DynamicMesh(r.inner->mesh()); },
            doc::TimeSeriesReader_read_mesh)
        .def("read_points_cells",
             [](const PyTimeSeriesReader& r) {
                 nb::object mesh_obj = nb::cast(DynamicMesh(r.inner->mesh()));
                 return nb::make_tuple(mesh_obj.attr("points"), mesh_obj.attr("cells"));
             },
             nb::sig("def read_points_cells(self) -> tuple[" MIO_POINTS ", list[CellBlock]]"),
             doc::TimeSeriesReader_read_points_cells)
        .def(
            "read_step",
            [](const PyTimeSeriesReader& r, size_t index) {
                nb::gil_scoped_release release;
                return r.inner->read_step(index);
            },
            nb::arg("index"), doc::TimeSeriesReader_read_step)
        .def(
            "read_data",
            [](const PyTimeSeriesReader& r, size_t index) {
                TimeStep step;
                {
                    nb::gil_scoped_release release;
                    step = r.inner->read_step(index);
                }
                nb::object step_obj = nb::cast(std::move(step));
                double t = nb::cast<double>(step_obj.attr("time"));
                nb::object pd = step_obj.attr("point_data").attr("to_dict")();
                nb::object cd = step_obj.attr("cell_data").attr("to_dict")();
                return nb::make_tuple(t, pd, cd);
            },
            nb::arg("index"),
            nb::sig("def read_data(self, index: int) -> tuple[float, dict[str, " MIO_NDARRAY "], dict[str, list["
                    MIO_NDARRAY "]]]"),
            doc::TimeSeriesReader_read_data);

    nb::class_<PyTimeSeriesWriter>(m, "TimeSeriesWriter", doc::TimeSeriesWriter)
        .def(
            "__init__",
            [](PyTimeSeriesWriter* self, nb::handle filepath, nb::object file_format, nb::kwargs kwargs) {
                const std::string path = to_filepath(filepath);
                const io::IOArgs args = to_ioargs(kwargs, file_format);
                std::unique_ptr<io::TimeSeriesWriter> writer;
                {
                    nb::gil_scoped_release release;
                    writer = io::open_time_series_writer(path, args);
                }
                new (self) PyTimeSeriesWriter(std::move(writer));
            },
            nb::arg("filepath"), nb::arg("file_format") = nb::none(), nb::arg("kwargs"),
            nb::sig("def __init__(self, filepath: " MIO_PATH ", file_format: str | None = None, " MIO_OPTS ") -> None"),
            doc::TimeSeriesWriter_init)
        .def("__enter__", [](nb::handle self) { return nb::borrow(self); }, nb::sig("def __enter__(self) -> TimeSeriesWriter"))
        .def(
            "__exit__",
            [](PyTimeSeriesWriter& w, nb::object, nb::object, nb::object) {
                nb::gil_scoped_release release;
                w.inner->close();
            },
            nb::arg().none(), nb::arg().none(), nb::arg().none(),
            nb::sig("def __exit__(self, exc_type: object, exc_value: object, traceback: object, /) -> None"))
        .def("close",
             [](PyTimeSeriesWriter& w) {
                 nb::gil_scoped_release release;
                 w.inner->close();
             },
             doc::writer_close)
        .def(
            "write_mesh",
            [](PyTimeSeriesWriter& w, const DynamicMesh& mesh) {
                nb::gil_scoped_release release;
                w.inner->write_mesh(mesh);
            },
            nb::arg("mesh"), doc::TimeSeriesWriter_write_mesh)
        .def(
            "write_points_cells",
            [](PyTimeSeriesWriter& w, nb::handle points, nb::object cells) {
                DynamicMesh mesh;
                mesh.points = points_from_py(points);
                assign_cells(mesh, cells);
                nb::gil_scoped_release release;
                w.inner->write_mesh(mesh);
            },
            nb::arg("points"), nb::arg("cells"),
            nb::sig("def write_points_cells(self, points: " MIO_ARRAY ", cells: " MIO_CELLS ") -> None"),
            doc::TimeSeriesWriter_write_points_cells)
        .def(
            "write_step",
            [](PyTimeSeriesWriter& w, const TimeStep& step) {
                nb::gil_scoped_release release;
                w.inner->write_step(step);
            },
            nb::arg("step"), doc::TimeSeriesWriter_write_step)
        .def(
            "write_data",
            [](PyTimeSeriesWriter& w, double time, nb::object point_data, nb::object cell_data, nb::object field_data) {
                TimeStep step = make_time_step(time, point_data, cell_data, field_data);
                nb::gil_scoped_release release;
                w.inner->write_step(step);
            },
            nb::arg("time"), nb::arg("point_data") = nb::none(), nb::arg("cell_data") = nb::none(),
            nb::arg("field_data") = nb::none(),
            nb::sig("def write_data(self, time: float, point_data: " MIO_FIELDS " | None = None, cell_data: " MIO_CELL_FIELDS
                    " | None = None, field_data: " MIO_FIELDS " | None = None) -> None"),
            doc::TimeSeriesWriter_write_data);

    m.def(
        "read_time_series",
        [](nb::handle filepath, nb::object file_format, nb::kwargs kwargs) {
            const std::string path = to_filepath(filepath);
            const io::IOArgs args = to_ioargs(kwargs, file_format);
            nb::gil_scoped_release release;
            return io::read_time_series(path, args);
        },
        nb::arg("filepath"), nb::arg("file_format") = nb::none(), nb::arg("kwargs"),
        nb::sig("def read_time_series(filepath: " MIO_PATH ", file_format: str | None = None, " MIO_OPTS ") -> TimeSeries"),
        doc::read_time_series);

    m.def(
        "write_time_series",
        [](nb::handle first, nb::handle second, nb::object file_format, nb::kwargs kwargs) {
            const DynamicTimeSeries* ts_ptr = nullptr;
            std::string path;
            if (nb::try_cast<const DynamicTimeSeries*>(second, ts_ptr) && ts_ptr)
            {
                path = to_filepath(first);
            }
            else if (nb::try_cast<const DynamicTimeSeries*>(first, ts_ptr) && ts_ptr)
            {
                path = to_filepath(second);
            }
            else
            {
                throw nb::type_error("write_time_series() expects (filename, ts, ...) or (ts, filename, ...)");
            }
            const io::IOArgs args = to_ioargs(kwargs, file_format);
            nb::gil_scoped_release release;
            io::write_time_series(*ts_ptr, path, args);
        },
        nb::arg("filename"), nb::arg("ts"), nb::arg("file_format") = nb::none(), nb::arg("kwargs"),
        nb::sig("def write_time_series(filename: " MIO_PATH " | TimeSeries, ts: TimeSeries | " MIO_PATH
                ", file_format: str | None = None, " MIO_OPTS ") -> None"),
        doc::write_time_series);
}

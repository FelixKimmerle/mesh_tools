#include "formats/io_vtu.hpp"
#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/unordered_map.h>
#include <nanobind/stl/vector.h>

#include <mesh_io.hpp>

#include <stdexcept>

namespace nb = nanobind;
using namespace mesh_tools;

// Helper to convert C++ DataVariant to NumPy array without copying
nb::object variant_to_numpy(DataVariant& var, size_t num_components)
{
    return std::visit(
        [num_components](auto& vec) -> nb::object {
            using T = typename std::decay_t<decltype(vec)>::value_type;
            size_t shape[2] = {vec.size() / num_components, num_components};

            // Return a nanobind ndarray referencing the vector's data
            // Omitting nb::shape allows it to be dynamic
            return nb::cast(nb::ndarray<nb::numpy, T>(vec.data(), 2, shape));
        },
        var);
}

// Map Python kwargs to IOArgs. bool must be tested FIRST because it subclasses
// int (isinstance(True, int) is True in Python and nanobind follows suit),
// so {"compress": True} would otherwise land in the variant as int.
static io::IOArgs kwargs_to_ioargs(const nb::kwargs& kwargs)
{
    io::IOArgs args;
    for (auto item : kwargs)
    {
        std::string key = nb::cast<std::string>(item.first);
        if (nb::isinstance<bool>(item.second))
        {
            args[key] = nb::cast<bool>(item.second);
        }
        else if (nb::isinstance<int>(item.second))
        {
            args[key] = nb::cast<int>(item.second);
        }
        else if (nb::isinstance<float>(item.second)) // Python float == C++ double
        {
            args[key] = nb::cast<double>(item.second);
        }
        else if (nb::isinstance<std::string>(item.second))
        {
            args[key] = nb::cast<std::string>(item.second);
        }
        else
        {
            throw std::invalid_argument("Unsupported kwarg type for key: " + key);
        }
    }
    return args;
}

NB_MODULE(mesh_io, m)
{
    // Register the format when the Python module is imported
    mesh_tools::io::vtu::register_format();

    // Bind the Field struct
    nb::class_<Field>(m, "Field")
        .def_prop_ro("name", [](const Field& f) { return f.name; })
        .def_prop_ro("num_components", [](const Field& f) { return f.num_components; })
        .def_prop_ro("data", [](Field& f) { return variant_to_numpy(f.data, f.num_components); });

    // Bind CellBlock so Python can reach per-block cell_data
    nb::class_<DynamicMesh::CellBlock>(m, "CellBlock")
        .def_prop_ro("name", [](const DynamicMesh::CellBlock& b) { return b.name; })
        .def_prop_ro("element_type",
                     [](const DynamicMesh::CellBlock& b) { return b.element_type.get_friendly_name(); })
        .def_prop_ro("num_cells", [](const DynamicMesh::CellBlock& b) {
            return std::visit(
                [&b](const auto& vec) {
                    return vec.size() / (b.element_type.num_linear_nodes ? b.element_type.num_linear_nodes : 1);
                },
                b.connectivity);
        })
        .def_rw("cell_data", &DynamicMesh::CellBlock::cell_data);

    // Bind the DynamicMesh
    nb::class_<DynamicMesh>(m, "Mesh")
        .def(nb::init<>())
        .def_rw("points", &DynamicMesh::points)
        .def_rw("point_data", &DynamicMesh::point_data)
        .def_rw("field_data", &DynamicMesh::field_data)
        .def_rw("cell_blocks", &DynamicMesh::cell_blocks)
        .def("merge_complex", &DynamicMesh::merge_complex)
        .def("__str__", [](const DynamicMesh& mesh) { return std::format("{}", mesh); })
        .def("__repr__", [](const DynamicMesh& mesh) { return std::format("{}", mesh); })
        .def("write", [](const DynamicMesh& self, const std::string& filepath, nb::kwargs kwargs) {
            // Route it to your standalone C++ I/O dispatcher
            io::write(self, filepath, kwargs_to_ioargs(kwargs));
        });

    // Bind the IO function mapping Python kwargs to IOArgs
    m.def("read", [](const std::string& filepath, nb::kwargs kwargs) {
        return io::read(filepath, kwargs_to_ioargs(kwargs));
    });

    // Bind write similarly
    m.def("write", [](const DynamicMesh& mesh, const std::string& filepath, nb::kwargs kwargs) {
        io::write(mesh, filepath, kwargs_to_ioargs(kwargs));
    });
}

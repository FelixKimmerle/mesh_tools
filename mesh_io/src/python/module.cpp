#include "formats/io_vtu.hpp"
#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/unordered_map.h>

#include <mesh_io.hpp>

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

NB_MODULE(mesh_io, m)
{
    // Register the format when the Python module is imported
    mesh_tools::io::vtu::register_format();

    // Bind the Field struct
    nb::class_<Field>(m, "Field")
        .def_prop_ro("name", [](const Field& f) { return f.name; })
        .def_prop_ro("data", [](Field& f) { return variant_to_numpy(f.data, f.num_components); });

    // Bind the DynamicMesh
    nb::class_<DynamicMesh>(m, "Mesh")
        .def(nb::init<>())
        .def_rw("points", &DynamicMesh::points)
        .def_rw("point_data", &DynamicMesh::point_data)
        .def_rw("cell_data", &DynamicMesh::field_data)
        .def("__str__", [](const DynamicMesh& mesh) { return std::format("{}", mesh); })
        .def("__repr__", [](const DynamicMesh& mesh) { return std::format("{}", mesh); })
        .def("write", [](const DynamicMesh& self, const std::string& filepath, nb::kwargs kwargs) {
            io::IOArgs args;
            for (auto item : kwargs)
            {
                std::string key = nb::cast<std::string>(item.first);
                if (nb::isinstance<int>(item.second))
                {
                    args[key] = nb::cast<int>(item.second);
                }
                else if (nb::isinstance<bool>(item.second))
                {
                    args[key] = nb::cast<bool>(item.second);
                }
                else if (nb::isinstance<std::string>(item.second))
                {
                    args[key] = nb::cast<std::string>(item.second);
                }
                else if (nb::isinstance<float>(item.second))
                {
                    args[key] = nb::cast<double>(item.second);
                }
            }
            // Route it to your standalone C++ I/O dispatcher
            io::write(self, filepath, args);
        });

    // Bind the IO function mapping Python kwargs to IOArgs
    m.def("read", [](const std::string& filepath, nb::kwargs kwargs) {
        io::IOArgs args;
        for (auto item : kwargs)
        {
            // item is a std::pair<nb::handle, nb::handle>
            std::string key = nb::cast<std::string>(item.first);
            if (nb::isinstance<int>(item.second))
            {
                args[key] = nb::cast<int>(item.second);
            }
            else if (nb::isinstance<bool>(item.second))
            {
                args[key] = nb::cast<bool>(item.second);
            }
            else if (nb::isinstance<std::string>(item.second))
            {
                args[key] = nb::cast<std::string>(item.second);
            }
            else if (nb::isinstance<float>(item.second))
            {
                args[key] = nb::cast<double>(item.second);
            }
        }
        return io::read(filepath, args);
    });

    // Bind write similarly
    m.def("write", [](const DynamicMesh& mesh, const std::string& filepath, nb::kwargs kwargs) {
        io::IOArgs args;
        for (auto item : kwargs)
        {
            std::string key = nb::cast<std::string>(item.first);
            if (nb::isinstance<int>(item.second))
                args[key] = nb::cast<int>(item.second);
            else if (nb::isinstance<bool>(item.second))
                args[key] = nb::cast<bool>(item.second);
            else if (nb::isinstance<std::string>(item.second))
                args[key] = nb::cast<std::string>(item.second);
        }
        io::write(mesh, filepath, args);
    });
}

// Python bindings of mesh_proc (nanobind).
//
// Every function takes and returns mesh_io.Mesh objects: the type is bound by the mesh_io
// module (imported on load) and shared through nanobind, so meshes go back and forth without
// conversion code on the Python side. mesh_proc computes on Mesh<int64_t, double>; each call
// converts the mesh on the way in (and out), which keeps the bindings simple and explicit.
//
// Ids and node order follow mesh_io's C++ conventions (internal "prism" node order, element
// ids over all cell blocks: block 0 first), the same as mesh_proc's C++ API.
#include "core/cell_geometry.hpp"
#include "core/field_values.hpp"
#include "core/filters/gradient.hpp"
#include "core/geometry.hpp"
#include "core/subset.hpp"
#include "core/surface.hpp"
#include "core/topology/mesh_topology.hpp"
#include "core/triangulation.hpp"

#include <mesh.hpp>

#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/vector.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace nb = nanobind;
using namespace nb::literals;
using namespace mesh_tools;
using proc::Mesh64;

namespace
{

template <class T> using Array = nb::ndarray<nb::numpy, T>;

// A NumPy array that owns `values` (shape given, row-major).
template <class T> Array<T> to_numpy(std::vector<T> values, std::vector<size_t> shape)
{
    auto* data = new std::vector<T>(std::move(values));
    nb::capsule owner(data, [](void* p) noexcept { delete static_cast<std::vector<T>*>(p); });
    return Array<T>(data->data(), shape.size(), shape.data(), owner);
}

Mesh64 to64(const DynamicMesh& mesh)
{
    return mesh.cast<int64_t, double>();
}

proc::FieldLocation parse_location(const std::string& s)
{
    if (s == "point")
    {
        return proc::FieldLocation::Point;
    }
    if (s == "cell")
    {
        return proc::FieldLocation::Cell;
    }
    throw std::invalid_argument("location must be 'point' or 'cell', not '" + s + "'");
}

proc::ComplexPart parse_part(const std::string& s)
{
    if (s == "magnitude" || s == "abs")
    {
        return proc::ComplexPart::Magnitude;
    }
    if (s == "real")
    {
        return proc::ComplexPart::Real;
    }
    if (s == "imag")
    {
        return proc::ComplexPart::Imaginary;
    }
    if (s == "phase")
    {
        return proc::ComplexPart::Phase;
    }
    throw std::invalid_argument("part must be 'magnitude', 'real', 'imag' or 'phase', not '" + s + "'");
}

// uint32 ids with no_id -> int64 with -1
int64_t id_or_minus_one(uint32_t id)
{
    return id == proc::no_id ? -1 : int64_t(id);
}

// A CSR relation (offsets, values) as two arrays.
template <class Get> std::pair<Array<int64_t>, Array<int64_t>> csr(size_t n, Get get)
{
    std::vector<int64_t> offsets{0};
    std::vector<int64_t> values;
    offsets.reserve(n + 1);
    for (size_t i = 0; i < n; ++i)
    {
        for (uint32_t v : get(uint32_t(i)))
        {
            values.push_back(int64_t(v));
        }
        offsets.push_back(int64_t(values.size()));
    }
    const size_t nv = values.size();
    return {to_numpy(std::move(offsets), {n + 1}), to_numpy(std::move(values), {nv})};
}

struct Topology
{
    std::shared_ptr<const proc::MeshTopology> t;
};

} // namespace

NB_MODULE(mesh_proc, m)
{
    // registers mesh_io.Mesh, which every function here takes or returns
    nb::module_::import_("mesh_io");

    m.doc() = "mesh_proc: geometry, topology and filters on mesh_io meshes";

    // ------------------------------------------------------------------ mesh -> mesh
    m.def(
        "extract_surface", [](const DynamicMesh& mesh) { return proc::extract_surface(to64(mesh)).to_dynamic(); },
        "mesh"_a,
        "The outer surface: unshared faces of 3D cells plus all 2D cells, as 'boundary_triangles' / "
        "'boundary_quads' blocks. Points and point data are kept; every cell carries the int64 cell data "
        "'original_block_id' and 'original_cell_id'.");
    m.def(
        "extract_cell_surfaces",
        [](const DynamicMesh& mesh) { return proc::extract_cell_surfaces(to64(mesh)).to_dynamic(); }, "mesh"_a,
        "Every face of every 2D / 3D cell (interior faces once per adjacent cell), with the same blocks and "
        "'original_*' cell data as extract_surface().");
    m.def(
        "extract_cells",
        [](const DynamicMesh& mesh, nb::ndarray<int64_t, nb::shape<-1, 2>, nb::c_contig, nb::device::cpu> cells) {
            std::vector<proc::CellRef> refs(cells.shape(0));
            for (size_t i = 0; i < refs.size(); ++i)
            {
                refs[i] = {uint32_t(cells(i, 0)), uint64_t(cells(i, 1))};
            }
            return proc::extract_cells(to64(mesh), refs).to_dynamic();
        },
        "mesh"_a, "cells"_a,
        "A mesh made of the given cells only: `cells` is an (n, 2) int64 array of (block, cell). Same cell "
        "blocks as `mesh`, only the points used (renumbered), no point / cell data.");
    m.def(
        "triangulate", [](const DynamicMesh& mesh) { return proc::triangulate(to64(mesh)).to_dynamic(); }, "mesh"_a,
        "A copy with every quad block split into triangles (along the shorter diagonal); cell data is repeated "
        "for both triangles.");

    // ------------------------------------------------------------------ geometry
    m.def(
        "bounds",
        [](const DynamicMesh& mesh) {
            const proc::Aabb box = proc::compute_bounds(to64(mesh));
            return std::make_pair(to_numpy(std::vector<double>{box.min.x(), box.min.y(), box.min.z()}, {3}),
                                  to_numpy(std::vector<double>{box.max.x(), box.max.y(), box.max.z()}, {3}));
        },
        "mesh"_a, "(min, max) corners of the bounding box of all points.");
    m.def(
        "cell_centers",
        [](const DynamicMesh& mesh) {
            nb::list out;
            for (const auto& block : proc::compute_cell_centers(to64(mesh)))
            {
                std::vector<double> xyz;
                xyz.reserve(3 * block.size());
                for (const auto& c : block)
                {
                    xyz.insert(xyz.end(), {c.x(), c.y(), c.z()});
                }
                out.append(to_numpy(std::move(xyz), {block.size(), 3}));
            }
            return out;
        },
        "mesh"_a, "Vertex averages of all cells: one (n, 3) array per cell block.");
    m.def(
        "mean_edge_length", [](const DynamicMesh& mesh) { return proc::mean_edge_length(to64(mesh)); }, "mesh"_a,
        "Mean length of the edges of all cells (every cell counting its own edges): a typical element size.");

    // ------------------------------------------------------------------ fields
    m.def(
        "add_gradient",
        [](DynamicMesh& mesh, const std::string& field, int component, const std::string& location,
           const std::string& name) {
            Mesh64 m64 = to64(mesh);
            proc::GradientOptions opt;
            opt.field = field;
            opt.component = component;
            opt.output = parse_location(location);
            opt.output_name = name;
            const std::string out = proc::add_gradient(m64, opt);
            if (opt.output == proc::FieldLocation::Point)
            {
                mesh.point_data[out] = m64.point_data.at(out);
            }
            else
            {
                for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
                {
                    mesh.cell_blocks[b].cell_data[out] = m64.cell_blocks[b].cell_data.at(out);
                }
            }
            return out;
        },
        "mesh"_a, "field"_a, "component"_a = 0, "location"_a = "point", "name"_a = "",
        "Gradient of the point data array `field` (one component; -1: its magnitude), added to `mesh` as a "
        "3-component float64 array at the points or cells (location 'point' / 'cell'). Least squares fit per "
        "cell (exact for simplices). Returns the name of the new array (default 'grad(<field>)').");
    m.def(
        "field_range",
        [](const DynamicMesh& mesh, const std::string& name, const std::string& location, int component,
           const std::string& part) {
            proc::ValueRange range;
            const proc::ComplexPart p = parse_part(part);
            if (parse_location(location) == proc::FieldLocation::Point)
            {
                range = proc::field_range(mesh.point_data.at(name), component, p);
            }
            else
            {
                for (const auto& block : mesh.cell_blocks)
                {
                    if (auto it = block.cell_data.find(name); it != block.cell_data.end())
                    {
                        range.merge(proc::field_range(it->second, component, p));
                    }
                }
            }
            return std::make_tuple(range.min, range.max, range.non_finite);
        },
        "mesh"_a, "name"_a, "location"_a = "point", "component"_a = -1, "part"_a = "magnitude",
        "(min, max, non_finite) of one component (-1: the magnitude) of a point or cell data array; complex "
        "values are reduced with `part` ('magnitude', 'real', 'imag', 'phase') first.");

    // ------------------------------------------------------------------ topology
    nb::class_<Topology>(m, "Topology",
                         "Ids and adjacency of all entities: nodes, edges, faces (unique, original or induced) "
                         "and elements (the cells, numbered over all blocks). Arrays are int64; -1 means none.")
        .def_prop_ro("num_nodes", [](const Topology& t) { return t.t->num_nodes(); })
        .def_prop_ro("num_edges", [](const Topology& t) { return t.t->num_edges(); })
        .def_prop_ro("num_faces", [](const Topology& t) { return t.t->num_faces(); })
        .def_prop_ro("num_elements", [](const Topology& t) { return t.t->num_elements(); })
        .def(
            "element_id",
            [](const Topology& t, uint32_t block, uint64_t cell) { return t.t->element_id({block, cell}); }, "block"_a,
            "cell"_a)
        .def(
            "element_cell",
            [](const Topology& t, uint32_t element) {
                const proc::CellRef c = t.t->element_cell(element);
                return std::make_pair(c.block, c.cell);
            },
            "element"_a, "(block, cell) of an element id.")
        .def(
            "edge_nodes",
            [](const Topology& t) {
                std::vector<int64_t> v;
                v.reserve(2 * t.t->num_edges());
                for (uint32_t e = 0; e < t.t->num_edges(); ++e)
                {
                    const auto n = t.t->edge_nodes(e);
                    v.insert(v.end(), {int64_t(n[0]), int64_t(n[1])});
                }
                return to_numpy(std::move(v), {t.t->num_edges(), 2});
            },
            "(edges, 2) node ids per edge.")
        .def(
            "face_nodes",
            [](const Topology& t) {
                std::vector<int64_t> v(4 * t.t->num_faces(), -1);
                for (uint32_t f = 0; f < t.t->num_faces(); ++f)
                {
                    const auto n = t.t->face_nodes(f);
                    for (size_t k = 0; k < n.size(); ++k)
                    {
                        v[4 * f + k] = int64_t(n[k]);
                    }
                }
                return to_numpy(std::move(v), {t.t->num_faces(), 4});
            },
            "(faces, 4) node ids per face in mesh_io node order; triangles have -1 in the last column.")
        .def(
            "edge_element",
            [](const Topology& t) {
                std::vector<int64_t> v(t.t->num_edges());
                for (uint32_t e = 0; e < v.size(); ++e)
                {
                    v[e] = id_or_minus_one(t.t->edge_element(e));
                }
                return to_numpy(std::move(v), {t.t->num_edges()});
            },
            "Per edge: the 1D element of the file it is, or -1 (induced by a 2D / 3D element).")
        .def(
            "face_element",
            [](const Topology& t) {
                std::vector<int64_t> v(t.t->num_faces());
                for (uint32_t f = 0; f < v.size(); ++f)
                {
                    v[f] = id_or_minus_one(t.t->face_element(f));
                }
                return to_numpy(std::move(v), {t.t->num_faces()});
            },
            "Per face: the 2D element of the file it is, or -1 (induced by a 3D element).")
        .def(
            "element_faces",
            [](const Topology& t) {
                return csr(t.t->num_elements(), [&](uint32_t e) { return t.t->element_faces(e); });
            },
            "(offsets, faces): faces of element e are faces[offsets[e]:offsets[e+1]] (3D: one per facet, 2D: the "
            "element itself).")
        .def(
            "element_edges",
            [](const Topology& t) {
                return csr(t.t->num_elements(), [&](uint32_t e) { return t.t->element_edges(e); });
            },
            "(offsets, edges) per element.")
        .def(
            "face_edges",
            [](const Topology& t) { return csr(t.t->num_faces(), [&](uint32_t f) { return t.t->face_edges(f); }); },
            "(offsets, edges) per face.")
        .def(
            "face_volumes",
            [](const Topology& t) { return csr(t.t->num_faces(), [&](uint32_t f) { return t.t->face_volumes(f); }); },
            "(offsets, elements): the volume elements having each face on their boundary (1: outer surface, "
            "2: interior).");

    m.def(
        "topology",
        [](const DynamicMesh& mesh) {
            return Topology{std::make_shared<const proc::MeshTopology>(proc::build_topology(to64(mesh)))};
        },
        "mesh"_a, "Builds the Topology of a mesh (parallel).");

    // ------------------------------------------------------------------ generators
    nb::module_ gen = m.def_submodule("generate", "Meshes with known geometry and topology");
    gen.def(
        "uv_sphere",
        [](uint64_t longitude, uint64_t latitude) { return generate_uv_sphere(longitude, latitude).to_dynamic(); },
        "longitude"_a, "latitude"_a, "Unit UV sphere surface (triangles), `longitude` x `latitude` subdivisions.");
}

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
#include "core/generators/surface_generators.hpp"
#include "core/harmonic.hpp"
#include "core/subset.hpp"
#include "core/surface.hpp"
#include "core/surface/bodies.hpp"
#include "core/surface/cohomology.hpp"
#include "core/surface/surface_mesh.hpp"
#include "core/surface/surface_topology.hpp"
#include "core/topology/mesh_topology.hpp"
#include "core/triangulation.hpp"

#include <mesh.hpp>
#include <nb_numpy.hpp>

#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/vector.h>

#include <algorithm>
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

using mesh_tools::python::Array;
using mesh_tools::python::to_numpy;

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

Eigen::Vector3d vec(const std::array<double, 3>& a)
{
    return {a[0], a[1], a[2]};
}

Array<int64_t> csr_items(const proc::Csr& c)
{
    return to_numpy(c.items, {c.items.size()});
}
Array<int64_t> csr_offsets(const proc::Csr& c)
{
    return to_numpy(c.offsets, {c.offsets.size()});
}

// (row, col, val, shape): scipy.sparse.coo_matrix((val, (row, col)), shape=shape)
nb::tuple incidence_to_py(const proc::Incidence& d)
{
    return nb::make_tuple(to_numpy(d.row, {d.row.size()}), to_numpy(d.col, {d.col.size()}),
                          to_numpy(d.val, {d.val.size()}), nb::make_tuple(d.rows, d.cols));
}

Array<double> cochains_to_numpy(const std::vector<proc::Cochain>& z, size_t ne)
{
    std::vector<double> v;
    v.reserve(z.size() * ne);
    for (const auto& c : z)
    {
        v.insert(v.end(), c.value.begin(), c.value.end());
    }
    return to_numpy(std::move(v), {z.size(), ne});
}

Array<int64_t> int_matrix(const std::vector<std::vector<int>>& m, size_t cols)
{
    std::vector<int64_t> v;
    for (const auto& row : m)
    {
        v.insert(v.end(), row.begin(), row.end());
    }
    return to_numpy(std::move(v), {m.size(), cols});
}

std::vector<Eigen::Vector3d> points_from(nb::ndarray<double, nb::shape<-1, 3>, nb::c_contig, nb::device::cpu> a)
{
    std::vector<Eigen::Vector3d> out;
    for (size_t i = 0; i < a.shape(0); ++i)
    {
        out.emplace_back(a(i, 0), a(i, 1), a(i, 2));
    }
    return out;
}

// mesh -> mesh: surfaces, subsets, triangulation
void bind_meshes(nb::module_& m)
{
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
}

// geometry
void bind_geometry(nb::module_& m)
{
    m.def(
        "bounds",
        [](const DynamicMesh& mesh) {
            const proc::Aabb box = proc::compute_bounds(to64(mesh));
            return std::make_pair(to_numpy(std::vector<double>{box.min.x(), box.min.y(), box.min.z()}, {3}),
                                  to_numpy(std::vector<double>{box.max.x(), box.max.y(), box.max.z()}, {3}));
        },
        "mesh"_a, nb::sig("def bounds(mesh: mesh_io.Mesh) -> tuple[numpy.typing.NDArray[numpy.float64], numpy.typing.NDArray[numpy.float64]]"),
        "(min, max) corners of the bounding box of all points.");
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
        "mesh"_a, nb::sig("def cell_centers(mesh: mesh_io.Mesh) -> list[numpy.typing.NDArray[numpy.float64]]"),
        "Vertex averages of all cells: one (n, 3) array per cell block.");
    m.def(
        "mean_edge_length", [](const DynamicMesh& mesh) { return proc::mean_edge_length(to64(mesh)); }, "mesh"_a,
        "Mean length of the edges of all cells (every cell counting its own edges): a typical element size.");
}

// fields: gradient, ranges, real_at_phase
void bind_fields(nb::module_& m)
{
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
}

// surface meshes: operations, SurfaceTopology, cohomology
void bind_surface(nb::module_& m)
{
    // line meshes (curves) or triangle / quad meshes (surfaces), domains as cell data
    // dom_minus / dom_plus (the normal points out of dom_minus); see surface_mesh.hpp
    m.def(
        "flip_orientation", [](const DynamicMesh& mesh) { return proc::flip_orientation(to64(mesh)).to_dynamic(); },
        "mesh"_a, "Every cell reversed, dom_minus / dom_plus swapped.");
    m.def(
        "merge", [](const DynamicMesh& a, const DynamicMesh& b) { return proc::merge(to64(a), to64(b)).to_dynamic(); },
        "a"_a, "b"_a, "Disjoint union of two surface meshes (no points merged).");
    m.def(
        "transformed",
        [](const DynamicMesh& mesh, double scale, std::array<double, 3> shift,
           std::optional<std::array<std::array<double, 3>, 3>> matrix) {
            if (matrix)
            {
                Eigen::Matrix3d A;
                for (int i = 0; i < 3; ++i)
                {
                    for (int j = 0; j < 3; ++j)
                    {
                        A(i, j) = scale * (*matrix)[i][j];
                    }
                }
                return proc::transformed(to64(mesh), A, vec(shift)).to_dynamic();
            }
            return proc::transformed(to64(mesh), scale, vec(shift)).to_dynamic();
        },
        "mesh"_a, "scale"_a = 1.0, "shift"_a = std::array<double, 3>{0, 0, 0}, "matrix"_a = nb::none(),
        "x -> scale x + shift, or with a 3x3 `matrix`: x -> scale (matrix x) + shift (rotations: see rotation()). "
        "A mirror (det < 0) turns the normals around: follow it with flip_orientation.");
    m.def(
        "rotation",
        [](std::array<double, 3> axis, double angle) {
            const Eigen::Matrix3d R = proc::rotation_matrix(vec(axis), angle);
            std::vector<double> out(9);
            for (int i = 0; i < 3; ++i)
            {
                for (int j = 0; j < 3; ++j)
                {
                    out[3 * i + j] = R(i, j);
                }
            }
            return to_numpy(std::move(out), {3, 3});
        },
        "axis"_a, "angle"_a, "3x3 rotation matrix: `angle` radians (right-handed) about `axis`.");
    m.def(
        "pushed_loop",
        [](const DynamicMesh& mesh, nb::ndarray<const int64_t, nb::ndim<1>, nb::c_contig, nb::device::cpu> nodes,
           double offset) {
            const Mesh64 m64 = to64(mesh);
            const auto t = proc::build_surface_topology(m64);
            proc::EdgeLoop l;
            l.nodes.assign(nodes.data(), nodes.data() + nodes.shape(0));
            const auto pts = proc::pushed_loop(m64, t, l, offset);
            std::vector<double> out;
            for (const auto& p : pts)
            {
                out.insert(out.end(), {p.x(), p.y(), p.z()});
            }
            return to_numpy(std::move(out), {pts.size(), 3});
        },
        "mesh"_a, "nodes"_a, "offset"_a,
        "The closed loop through `nodes` moved off the surface along the area-weighted vertex normals by "
        "`offset` times the local mesh size (positive: along the normals, e.g. into the air).");
    m.def(
        "solid_bodies",
        [](const DynamicMesh& mesh) {
            const Mesh64 m64 = to64(mesh);
            const auto t = proc::build_surface_topology(m64);
            const auto b = proc::solid_bodies(m64, t);
            auto ints = [](const std::vector<int>& v) {
                return to_numpy(std::vector<int64_t>(v.begin(), v.end()), {v.size()});
            };
            nb::dict d;
            d["num_bodies"] = b.num_bodies;
            d["body_of_cell"] = ints(b.body_of_cell);
            d["body_of_component"] = ints(b.body_of_component);
            d["depth_of_component"] = ints(b.depth_of_component);
            d["parent_of_component"] = ints(b.parent_of_component);
            d["component_flipped"] = to_numpy(std::vector<uint8_t>(b.component_flipped.begin(), b.component_flipped.end()),
                                              {b.component_flipped.size()});
            d["component_volume"] = to_numpy(b.component_volume, {b.component_volume.size()});
            d["body_volume"] = to_numpy(b.body_volume, {b.body_volume.size()});
            d["body_parent"] = ints(b.body_parent);
            d["outer_component"] = ints(b.outer_component);
            d["needs_orientation"] = std::any_of(b.component_flipped.begin(), b.component_flipped.end(),
                                                 [](bool f) { return f; });
            return d;
        },
        "mesh"_a,
        "Solid bodies of a closed surface from the geometry alone (no domain tags): a component enclosed by an "
        "even number of others bounds a solid, an odd number a cavity of the solid around it (winding numbers). "
        "num_bodies; body_of_cell; per component: body, depth, parent (innermost enclosing component), flipped "
        "(normals into the solid), signed volume; per body: solid volume, parent body (whose cavity contains it), "
        "outer component; needs_orientation. Cells are numbered over all blocks.");
    m.def(
        "orient_solids",
        [](const DynamicMesh& mesh) {
            const Mesh64 m64 = to64(mesh);
            const auto t = proc::build_surface_topology(m64);
            return proc::orient_solids(m64, t, proc::solid_bodies(m64, t)).to_dynamic();
        },
        "mesh"_a,
        "The mesh with normals out of the solids (flipped components reversed) and the domains set: dom_minus = "
        "body + 1 on the solid side, dom_plus = 0 (air, including cavities).");
    m.def(
        "with_domains",
        [](const DynamicMesh& mesh, int32_t dm, int32_t dp) {
            return proc::with_domains(to64(mesh), dm, dp).to_dynamic();
        },
        "mesh"_a, "dom_minus"_a, "dom_plus"_a, "The same cells with the given domains everywhere.");
    m.def(
        "refine_uniform", [](const DynamicMesh& mesh) { return proc::refine_uniform(to64(mesh)).to_dynamic(); },
        "mesh"_a, "Red refinement: lines into 2, triangles and quads into 4 (shared edge midpoints).");
    m.def(
        "enclosed_volume",
        [](const DynamicMesh& mesh, int32_t domain) { return proc::enclosed_volume(to64(mesh), domain); }, "mesh"_a,
        "domain"_a,
        "Signed volume (surfaces) or area (curves) of the region `domain`; positive when the normals point out "
        "of it.");
    m.def(
        "total_measure", [](const DynamicMesh& mesh) { return proc::total_measure(to64(mesh)); }, "mesh"_a,
        "Total length (curves) or area (surfaces).");

    nb::class_<proc::SurfaceTopology>(
        m, "SurfaceTopology",
        "Oriented topology of a surface mesh: facets (edges of surfaces, oriented low -> high node id, with "
        "the ids of Topology; nodes of curves), cell / facet signs, components, boundary and non-manifold "
        "facets. Cells are numbered over all blocks. Arrays are int64, -1 means none.")
        .def_ro("dim", &proc::SurfaceTopology::dim, "3: surface, 2: curves")
        .def_ro("num_nodes", &proc::SurfaceTopology::num_nodes, "The number of points of the mesh.")
        .def_prop_ro("num_cells", &proc::SurfaceTopology::num_cells, "The number of cells (all blocks).")
        .def_prop_ro(
            "num_edges", [](const proc::SurfaceTopology& t) { return t.edges.size(); },
            "The number of facets: edges of a surface, nodes of a curve.")
        .def_ro("num_components", &proc::SurfaceTopology::num_components, "The number of connected components.")
        .def_ro("consistently_oriented", &proc::SurfaceTopology::consistently_oriented,
                "Whether every interior facet is passed in opposite directions by its two cells.")
        .def_prop_ro(
            "edges",
            [](const proc::SurfaceTopology& t) {
                std::vector<int64_t> v;
                for (const auto& e : t.edges)
                {
                    v.insert(v.end(), {e[0], e[1]});
                }
                return to_numpy(std::move(v), {t.edges.size(), 2});
            },
            "(edges, 2) node ids of each facet, low id first.", nb::rv_policy::move)
        .def_prop_ro(
            "cell_edges",
            [](const proc::SurfaceTopology& t) {
                std::vector<int64_t> v;
                for (const auto& e : t.cell_edges)
                {
                    v.insert(v.end(), e.begin(), e.end());
                }
                return to_numpy(std::move(v), {t.cell_edges.size(), 4});
            },
            "(cells, 4) facet ids of each cell in cell order (-1 for unused columns: triangles, lines).",
            nb::rv_policy::move)
        .def_prop_ro(
            "cell_edge_sign",
            [](const proc::SurfaceTopology& t) {
                std::vector<int8_t> v;
                for (const auto& e : t.cell_edge_sign)
                {
                    v.insert(v.end(), e.begin(), e.end());
                }
                return to_numpy(std::move(v), {t.cell_edge_sign.size(), 4});
            },
            "(cells, 4) int8: +1 where the cell passes the facet in its direction (low -> high), -1 against it, "
            "0 unused.",
            nb::rv_policy::move)
        .def_prop_ro(
            "cells",
            [](const proc::SurfaceTopology& t) {
                std::vector<int64_t> v;
                for (const auto& c : t.cells)
                {
                    v.insert(v.end(), {int64_t(c.block), int64_t(c.cell)});
                }
                return to_numpy(std::move(v), {t.cells.size(), 2});
            },
            "(cells, 2): (block, cell) of every cell", nb::rv_policy::move)
        .def_prop_ro(
            "component", [](const proc::SurfaceTopology& t) { return to_numpy(t.component, {t.component.size()}); },
            "(cells,) the connected component of each cell.", nb::rv_policy::move)
        .def_prop_ro(
            "boundary_edges",
            [](const proc::SurfaceTopology& t) { return to_numpy(t.boundary_edges, {t.boundary_edges.size()}); },
            "Ids of the facets with only one cell (the boundary of an open surface).", nb::rv_policy::move)
        .def_prop_ro(
            "nonmanifold_edges",
            [](const proc::SurfaceTopology& t) { return to_numpy(t.nonmanifold_edges, {t.nonmanifold_edges.size()}); },
            "Ids of the facets with more than two cells.", nb::rv_policy::move)
        .def(
            "edge_cells",
            [](const proc::SurfaceTopology& t) {
                return std::make_pair(csr_offsets(t.edge_cells), csr_items(t.edge_cells));
            },
            "(offsets, cells): the cells of facet e are cells[offsets[e]:offsets[e+1]].")
        .def(
            "node_cells",
            [](const proc::SurfaceTopology& t) {
                return std::make_pair(csr_offsets(t.node_cells), csr_items(t.node_cells));
            },
            "(offsets, cells): the cells of node n are cells[offsets[n]:offsets[n+1]].")
        .def(
            "components",
            [](const proc::SurfaceTopology& t) {
                nb::list out;
                for (const auto& c : proc::component_info(t))
                {
                    nb::dict d;
                    d["cells"] = c.cells;
                    d["nodes"] = c.nodes;
                    d["edges"] = c.edges;
                    d["boundary_edges"] = c.boundary_edges;
                    d["euler"] = c.euler;
                    d["genus"] = c.genus;
                    d["closed"] = c.closed;
                    out.append(d);
                }
                return out;
            },
            nb::sig("def components(self) -> list[dict[str, int | bool]]"),
            "One dict per connected component: cells, nodes, edges, boundary_edges (counts), euler (V - E + F), "
            "genus, closed.")
        .def(
            "edge_node_incidence",
            [](const proc::SurfaceTopology& t) { return incidence_to_py(proc::edge_node_incidence(t)); },
            nb::sig("def edge_node_incidence(self) -> tuple[numpy.typing.NDArray[numpy.int64], numpy.typing.NDArray[numpy.int64], numpy.typing.NDArray[numpy.float64], tuple[int, int]]"),
            "(row, col, val, shape) of the facet-node incidence (the discrete gradient, d0), for "
            "scipy.sparse.coo_matrix((val, (row, col)), shape=shape).")
        .def(
            "cell_edge_incidence",
            [](const proc::SurfaceTopology& t) { return incidence_to_py(proc::cell_edge_incidence(t)); },
            nb::sig("def cell_edge_incidence(self) -> tuple[numpy.typing.NDArray[numpy.int64], numpy.typing.NDArray[numpy.int64], numpy.typing.NDArray[numpy.float64], tuple[int, int]]"),
            "(row, col, val, shape) of the cell-facet incidence (the discrete curl, d1; its transpose is the "
            "boundary), for scipy.sparse.coo_matrix((val, (row, col)), shape=shape).");

    m.def(
        "surface_topology", [](const DynamicMesh& mesh) { return proc::build_surface_topology(to64(mesh)); }, "mesh"_a,
        "The oriented SurfaceTopology of a line or triangle / quad mesh.");
    m.def(
        "surface_cohomology",
        [](const DynamicMesh& mesh) {
            const Mesh64 m64 = to64(mesh);
            const auto t = proc::build_surface_topology(m64);
            const auto s = proc::surface_cohomology(t);
            const size_t ne = t.edges.size();
            nb::dict d;
            d["genus"] = s.genus;
            nb::list gens;
            for (const auto& l : s.generators)
            {
                nb::dict g;
                g["edges"] = to_numpy(l.edges, {l.edges.size()});
                g["orient"] = to_numpy(std::vector<int64_t>(l.orient.begin(), l.orient.end()), {l.orient.size()});
                g["nodes"] = to_numpy(l.nodes, {l.nodes.size()});
                gens.append(g);
            }
            d["generators"] = gens;
            d["dual"] = cochains_to_numpy(s.dual, ne);
            return d;
        },
        "mesh"_a, nb::sig("def surface_cohomology(mesh: mesh_io.Mesh) -> dict[str, typing.Any]"),
        "Homology and cohomology of a closed, oriented, manifold surface, from its connectivity only: genus; "
        "2g generator loops (edges, orient, nodes; tree-cotree); dual cochains (2g, edges) with "
        "dual[i](generator j) = delta_ij. Edge ids are those of surface_topology(mesh). Which loops bound "
        "inside or outside the solid depends on the geometry: see classify_loops().");
    m.def(
        "classify_loops",
        [](const DynamicMesh& mesh, const nb::dict& cohomology) {
            const Mesh64 m64 = to64(mesh);
            const auto t = proc::build_surface_topology(m64);
            const size_t ne = t.edges.size();
            proc::SurfaceCohomology c;
            c.genus = nb::cast<int>(cohomology["genus"]);
            using I1 = nb::ndarray<const int64_t, nb::ndim<1>, nb::c_contig, nb::device::cpu>;
            auto ints = [](nb::handle h) {
                const auto a = nb::cast<I1>(h);
                return std::vector<int64_t>(a.data(), a.data() + a.shape(0));
            };
            for (nb::handle h : nb::cast<nb::list>(cohomology["generators"]))
            {
                const auto g = nb::cast<nb::dict>(h);
                proc::EdgeLoop l;
                l.edges = ints(g["edges"]);
                const auto o = ints(g["orient"]);
                l.orient.assign(o.begin(), o.end());
                l.nodes = ints(g["nodes"]);
                for (int64_t e : l.edges)
                {
                    if (e < 0 || size_t(e) >= ne)
                    {
                        throw nb::value_error("classify_loops: generator edge ids do not match this mesh");
                    }
                }
                c.generators.push_back(std::move(l));
            }
            const auto dual = nb::cast<nb::ndarray<const double, nb::ndim<2>, nb::c_contig, nb::device::cpu>>(
                cohomology["dual"]);
            if (dual.shape(0) != c.generators.size() || dual.shape(1) != ne)
            {
                throw nb::value_error("classify_loops: 'dual' must be (2g, edges) for this mesh");
            }
            for (size_t i = 0; i < dual.shape(0); ++i)
            {
                c.dual.push_back({std::vector<double>(dual.data() + i * ne, dual.data() + (i + 1) * ne)});
            }
            const auto s = proc::classify_loops(m64, t, c);
            const size_t n2 = c.generators.size();
            nb::dict d;
            d["linking"] = int_matrix(s.linking, n2);
            d["inside_bounding"] = int_matrix(s.inside_bounding, n2);
            d["outside_bounding"] = int_matrix(s.outside_bounding, n2);
            d["inside_chains"] = cochains_to_numpy(s.inside_chains, ne);
            d["outside_chains"] = cochains_to_numpy(s.outside_chains, ne);
            d["current_fields"] = cochains_to_numpy(s.current_fields, ne);
            return d;
        },
        "mesh"_a, "cohomology"_a,
        nb::sig("def classify_loops(mesh: mesh_io.Mesh, cohomology: dict[str, typing.Any]) -> dict[str, typing.Any]"),
        "Classifies the generators of surface_cohomology(mesh) by the geometry (normals must point out of the "
        "solids): the linking matrix of the generators pushed inside / outside; the integer combinations of "
        "generators bounding inside (meridians) and outside (longitudes) and their chains (g, edges); "
        "current_fields (g, edges): closed cochains with period 1 on their inside-bounding loop and 0 on the "
        "outside-bounding ones. Raises RuntimeError if the linking matrix is not that of an embedded surface "
        "(pushed copies crossing the surface at thin walls or sharp edges).");
    m.def(
        "linking_number",
        [](nb::ndarray<double, nb::shape<-1, 3>, nb::c_contig, nb::device::cpu> a,
           nb::ndarray<double, nb::shape<-1, 3>, nb::c_contig, nb::device::cpu> b) {
            return proc::linking_number(points_from(a), points_from(b));
        },
        "a"_a, "b"_a, "Exact linking number of two closed polygons (n, 3) and (m, 3).");

    m.def(
        "real_at_phase",
        [](const DynamicMesh& mesh, double phase) {
            DynamicMesh out = mesh;
            proc::real_at_phase(out.point_data, phase);
            proc::real_at_phase(out.field_data, phase);
            for (auto& b : out.cell_blocks)
            {
                proc::real_at_phase(b.cell_data, phase);
            }
            return out;
        },
        "mesh"_a, "phase"_a,
        "A copy where every complex (time-harmonic) array u_hat is replaced by its physical value "
        "Re(u_hat exp(i phase)) at the phase omega t (float64); real arrays are kept.");
}

// time-harmonic fields and DFT
void bind_harmonic(nb::module_& m)
{
    m.def(
        "harmonic_time_series",
        [](const DynamicMesh& mesh, int steps_per_period, int periods, double frequency) {
            proc::TimeSeries64 s = proc::harmonic_time_series(to64(mesh), steps_per_period, periods, frequency);
            DynamicTimeSeries out;
            out.mesh = s.mesh.to_dynamic();
            out.steps = std::move(s.steps);
            return out;
        },
        "mesh"_a, "steps_per_period"_a = 24, "periods"_a = 1, "frequency"_a = 1.0,
        "The complex fields of `mesh` as a mesh_io.TimeSeries: u(t) = Re(u exp(i 2 pi f t)) at t_n = n / "
        "(steps_per_period f), n < steps_per_period * periods (loops seamlessly); real fields are copied into "
        "every step. Write it with mesh_io.write_time_series / TimeSeriesWriter (Exodus II, PVD).");
    m.def(
        "harmonics_of",
        [](const DynamicTimeSeries& series, size_t num_harmonics) {
            proc::TimeSeries64 s;
            s.mesh = series.mesh.cast<int64_t, double>();
            s.steps = series.steps;
            return proc::harmonics_of(s, num_harmonics).to_dynamic();
        },
        "series"_a, "num_harmonics"_a = 1,
        "The harmonics of a time series covering one period with equally spaced steps (the end not repeated): "
        "a mesh_io.Mesh with, for every real field u, the complex fields u_h0 (mean), u_h1 (fundamental), ... "
        "such that u(t_n) = Re sum_k u_hk exp(2 pi i k n / N).");
    m.def(
        "dft",
        [](nb::ndarray<double, nb::ndim<2>, nb::c_contig, nb::device::cpu> samples, size_t num_harmonics) {
            const size_t N = samples.shape(0), m_ = samples.shape(1);
            std::vector<Field> x;
            for (size_t n = 0; n < N; ++n)
            {
                x.push_back({"x", 1, std::vector<double>(samples.data() + n * m_, samples.data() + (n + 1) * m_)});
            }
            std::vector<std::complex<double>> out;
            for (const Field& h : proc::dft(x, num_harmonics))
            {
                const auto& v = std::get<std::vector<std::complex<double>>>(h.data);
                out.insert(out.end(), v.begin(), v.end());
            }
            return to_numpy(std::move(out), {num_harmonics + 1, m_});
        },
        "samples"_a, "num_harmonics"_a,
        "One-sided harmonics (num_harmonics + 1, m) of N real samples (N, m) of one period: h0 = mean, "
        "hk = 2/N sum_n x_n exp(-2 pi i k n / N) (Nyquist 1/N), so x_n = Re sum_k hk exp(2 pi i k n / N).");
    m.def(
        "idft",
        [](nb::ndarray<std::complex<double>, nb::ndim<2>, nb::c_contig, nb::device::cpu> harmonics,
           size_t num_samples) {
            const size_t K = harmonics.shape(0), m_ = harmonics.shape(1);
            std::vector<Field> h;
            for (size_t k = 0; k < K; ++k)
            {
                h.push_back(
                    {"h", 1,
                     std::vector<std::complex<double>>(harmonics.data() + k * m_, harmonics.data() + (k + 1) * m_)});
            }
            std::vector<double> out;
            for (const Field& x : proc::idft(h, num_samples))
            {
                const auto& v = std::get<std::vector<double>>(x.data);
                out.insert(out.end(), v.begin(), v.end());
            }
            return to_numpy(std::move(out), {num_samples, m_});
        },
        "harmonics"_a, "num_samples"_a, "The inverse of dft: (num_samples, m) real samples of one period.");
}

// MeshTopology
void bind_topology(nb::module_& m)
{
    nb::class_<Topology>(m, "Topology",
                         "Ids and adjacency of all entities: nodes, edges, faces (unique, original or induced) "
                         "and elements (the cells, numbered over all blocks). Arrays are int64; -1 means none.")
        .def_prop_ro(
            "num_nodes", [](const Topology& t) { return t.t->num_nodes(); }, "The number of nodes (points).")
        .def_prop_ro(
            "num_edges", [](const Topology& t) { return t.t->num_edges(); }, "The number of unique edges.")
        .def_prop_ro(
            "num_faces", [](const Topology& t) { return t.t->num_faces(); },
            "The number of unique faces (2D elements and faces of 3D elements).")
        .def_prop_ro(
            "num_elements", [](const Topology& t) { return t.t->num_elements(); },
            "The number of elements (cells of all blocks).")
        .def(
            "element_id",
            [](const Topology& t, uint32_t block, uint64_t cell) { return t.t->element_id({block, cell}); }, "block"_a,
            "cell"_a, "The element id of cell ``cell`` of block ``block``.")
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
}

// generators (submodule generate)
void bind_generators(nb::module_& m)
{
    nb::module_ gen = m.def_submodule("generate", "Meshes with known geometry and topology");
    using V3 = std::array<double, 3>;
    const V3 origin{0, 0, 0};
    gen.def(
        "icosphere",
        [](double radius, int level, V3 center, int inside, int outside) {
            return proc::gen::icosphere(radius, level, vec(center), inside, outside).to_dynamic();
        },
        "radius"_a, "level"_a, "center"_a = origin, "inside"_a = 1, "outside"_a = 0,
        "Icosahedron refined `level` times onto the sphere (20 * 4^level triangles), outward normals, "
        "dom_minus = inside, dom_plus = outside.");
    gen.def(
        "octasphere",
        [](double radius, int level, V3 center, int inside, int outside) {
            return proc::gen::octasphere(radius, level, vec(center), inside, outside).to_dynamic();
        },
        "radius"_a, "level"_a, "center"_a = origin, "inside"_a = 1, "outside"_a = 0,
        "Octahedron refined `level` times onto the sphere (8 * 4^level triangles), outward normals, "
        "dom_minus = inside, dom_plus = outside.");
    gen.def(
        "cubesphere",
        [](double radius, int n, bool mixed, V3 center, int inside, int outside) {
            return proc::gen::cubesphere(radius, n, mixed, vec(center), inside, outside).to_dynamic();
        },
        "radius"_a, "n"_a, "mixed"_a = false, "center"_a = origin, "inside"_a = 1, "outside"_a = 0,
        "Cube with n x n quads per face projected onto the sphere; `mixed` splits every second quad.");
    gen.def(
        "box",
        [](V3 lo, V3 hi, std::array<int, 3> n, bool triangles, int inside, int outside) {
            return proc::gen::box(vec(lo), vec(hi), n[0], n[1], n[2], triangles, inside, outside).to_dynamic();
        },
        "lo"_a, "hi"_a, "n"_a, "triangles"_a = false, "inside"_a = 1, "outside"_a = 0,
        "Surface of the box [lo, hi] with n = (nx, ny, nz) quads (or triangles).");
    gen.def(
        "torus",
        [](double R, double r, int nu, int nv, bool triangles, V3 center, int inside, int outside) {
            return proc::gen::torus(R, r, nu, nv, triangles, vec(center), inside, outside).to_dynamic();
        },
        "R"_a, "r"_a, "nu"_a, "nv"_a, "triangles"_a = true, "center"_a = origin, "inside"_a = 1, "outside"_a = 0,
        "Torus around the z axis (major radius R, minor radius r), nu x nv quads or triangle pairs; genus 1.");
    gen.def(
        "circle",
        [](double radius, int n, V3 center, int inside, int outside) {
            return proc::gen::circle(radius, n, vec(center), inside, outside).to_dynamic();
        },
        "radius"_a, "n"_a, "center"_a = origin, "inside"_a = 1, "outside"_a = 0,
        "Counter-clockwise circle of n line cells in the xy-plane.");
    gen.def(
        "annulus",
        [](double ro, double ri, int no, int ni, V3 center, int inside, int outside, int hole) {
            return proc::gen::annulus(ro, ri, no, ni, vec(center), inside, outside, hole).to_dynamic();
        },
        "r_outer"_a, "r_inner"_a, "n_outer"_a, "n_inner"_a, "center"_a = origin, "inside"_a = 1, "outside"_a = 0,
        "hole"_a = 2, "Annulus: outer circle (inside | outside) and inner circle (inside | hole).");
    gen.def(
        "rectangle",
        [](V3 lo, V3 hi, int nx, int ny, int inside, int outside) {
            return proc::gen::rectangle(vec(lo), vec(hi), nx, ny, inside, outside).to_dynamic();
        },
        "lo"_a, "hi"_a, "nx"_a, "ny"_a, "inside"_a = 1, "outside"_a = 0,
        "Counter-clockwise rectangle [lo, hi] in the xy-plane, nx / ny segments per side.");
    gen.def(
        "uv_sphere",
        [](int longitude, int latitude, double radius, V3 center, int inside, int outside) {
            return proc::gen::uv_sphere(longitude, latitude, radius, vec(center), inside, outside).to_dynamic();
        },
        "longitude"_a, "latitude"_a, "radius"_a = 1.0, "center"_a = origin, "inside"_a = 1, "outside"_a = 0,
        "Latitude / longitude sphere (triangles), `longitude` x `latitude` subdivisions, outward normals.");
}

} // namespace

NB_MODULE(mesh_proc, m)
{
    // registers mesh_io.Mesh, which every function here takes or returns
    nb::module_::import_("mesh_io");

    m.doc() = R"(Geometry, topology and filters on mesh_io meshes.

Every function takes and returns mesh_io.Mesh objects (or NumPy arrays); nothing changes the
mesh it gets unless its name says so (add_gradient).

Meshes
    extract_surface, extract_cell_surfaces, extract_cells, triangulate, refine_uniform,
    merge, transformed, flip_orientation, with_domains
Geometry
    bounds, cell_centers, mean_edge_length, total_measure, enclosed_volume
Fields
    add_gradient, field_range, real_at_phase
Time-harmonic fields
    dft, idft, harmonic_time_series, harmonics_of
Topology
    topology (Topology: ids and adjacency of nodes, edges, faces, elements),
    surface_topology (SurfaceTopology: oriented, with components, boundary, incidences),
    surface_cohomology, classify_loops, linking_number
Generators (mesh_proc.generate)
    icosphere, cubesphere, uv_sphere, box, torus, circle, annulus, rectangle

Surface meshes (lines, triangles, quads) carry the domains on both sides of each cell as the
int cell data 'dom_minus' / 'dom_plus': the normal points out of dom_minus into dom_plus.
Cells are addressed as (block, cell) pairs or as element ids numbered over all blocks.)";

    bind_meshes(m);
    bind_geometry(m);
    bind_fields(m);
    bind_surface(m);
    bind_harmonic(m);
    bind_topology(m);
    bind_generators(m);
}

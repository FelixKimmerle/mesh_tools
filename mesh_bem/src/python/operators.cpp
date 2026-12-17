// Python bindings of the operator-level API (mesh_bem/api/operators.hpp): spaces on a
// surface, Galerkin matrices (dense NumPy or H-matrix), the sparse coupling matrices (as
// COO triplets; the Python package turns them into scipy.sparse) and the data of a field.
//
//   surf = mesh_bem.Surface(mesh)                 # mesh_io.Mesh or mesh_bem.Mesh
//   P0, P1, RWG = surf.P0(), surf.P1(), surf.RWG()
//   V = mesh_bem.assemble("V", P0, P0)            # NumPy (n, n), complex
//   D = mesh_bem.divergence_matrix(RWG, P0)       # scipy.sparse
#include "docs.hpp"
#include <mesh_bem/api/operators.hpp>
#include <mesh_bem/kernel/kernels.hpp>

#include <nb_numpy.hpp>

#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/complex.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/vector.h>

#include <optional>

namespace nb = nanobind;
using namespace mesh_tools::bem;
using mesh_tools::python::to_numpy;
using namespace nb::literals;

namespace
{

// a closed or open surface mesh with its edge numbering, shared by all spaces on it (operators
// between spaces need the same mesh object)
struct Surface
{
    MeshPtr mesh;
    std::shared_ptr<const Topology> topo;

    SpacePtr space(SpaceKind kind, const std::optional<std::vector<int>>& cells) const
    {
        return make_space(mesh, kind, cells.value_or(std::vector<int>{}), topo);
    }
};

nb::ndarray<nb::numpy, cplx> dense_to_numpy(const Matrix<cplx>& M)
{
    auto* data = new std::vector<cplx>(M.data);
    nb::capsule owner(data, [](void* p) noexcept { delete static_cast<std::vector<cplx>*>(p); });
    size_t shape[2] = {size_t(M.rows), size_t(M.cols)};
    int64_t strides[2] = {1, int64_t(M.rows)}; // column-major
    return nb::ndarray<nb::numpy, cplx>(data->data(), 2, shape, owner, strides);
}

// (data, rows, cols, (m, n)): scipy.sparse.coo_matrix((data, (rows, cols)), shape)
nb::tuple triplets_to_python(const Triplets& t)
{
    return nb::make_tuple(to_numpy(t.v, {t.v.size()}), to_numpy(t.r, {t.r.size()}), to_numpy(t.c, {t.c.size()}),
                          nb::make_tuple(t.rows, t.cols));
}

// a Python callable f(x: (n, 3) float array) -> (n, 3) array (real or complex)
BatchFieldFn python_field(nb::callable f)
{
    return [f](std::span<const Vec3> x, std::span<CVec3> values) {
        std::vector<double> flat(3 * x.size());
        for (size_t i = 0; i < x.size(); ++i)
        {
            for (int d = 0; d < 3; ++d)
            {
                flat[3 * i + d] = x[i][d];
            }
        }
        nb::object out = f(to_numpy(flat, {x.size(), 3}));
        nb::module_ np = nb::module_::import_("numpy");
        auto a = nb::cast<nb::ndarray<cplx, nb::c_contig, nb::device::cpu>>(
            np.attr("ascontiguousarray")(out, "dtype"_a = np.attr("complex128")));
        MESH_BEM_CHECK(a.ndim() == 2 && a.shape(0) == x.size() && a.shape(1) == 3,
                       "field function must return an array of shape (n, 3)");
        const cplx* p = a.data();
        for (size_t i = 0; i < x.size(); ++i)
        {
            values[i] = CVec3{p[3 * i], p[3 * i + 1], p[3 * i + 2]};
        }
    };
}

QuadOptions quad_from(int singular_order)
{
    QuadOptions q;
    if (singular_order > 0)
    {
        q.singular = singular_order;
    }
    return q;
}

} // namespace

void bind_operators(nb::module_& m)
{
    nb::class_<Space>(m, "Space", "a discrete function space (P0, P1 or RWG) on a Surface")
        .def_prop_ro(
            "kind", [](const Space& s) { return to_string(s.kind); }, mesh_bem_doc::Space_kind)
        .def_prop_ro(
            "ndofs", [](const Space& s) { return s.ndofs; }, mesh_bem_doc::Space_ndofs)
        .def_prop_ro(
            "cells", [](const Space& s) { return to_numpy(s.cells, {s.cells.size()}); }, nb::rv_policy::move,
            mesh_bem_doc::Space_cells)
        .def_prop_ro(
            "parent_id", [](const Space& s) { return to_numpy(s.parent_id, {s.parent_id.size()}); },
            nb::rv_policy::move, "dof -> node (P1), edge (RWG) or cell (P0) id of the surface")
        .def_prop_ro("dof_points",
                     [](const Space& s) {
                         std::vector<double> p;
                         for (const auto& x : s.dof_points)
                         {
                             p.insert(p.end(), {x[0], x[1], x[2]});
                         }
                         return to_numpy(p, {s.dof_points.size(), 3});
                     },
                     nb::rv_policy::move, mesh_bem_doc::Space_dof_points)
        .def("__repr__", [](const Space& s) { return to_string(s.kind) + " space, " + std::to_string(s.ndofs) + " dofs"; });

    nb::class_<Surface>(m, "Surface",
                        "a surface mesh with its edge numbering; makes the spaces the operators act on. "
                        "Normals: as in the mesh (out of the solid for closed conductor surfaces).")
        .def(
            "__init__",
            [](Surface* self, const Mesh& mesh) {
                auto mp = std::make_shared<Mesh>(mesh);
                new (self) Surface{mp, std::make_shared<Topology>(build_topology(*mp))};
            },
            "mesh"_a, nb::sig("def __init__(self, mesh: Mesh | mesh_io.Mesh) -> None"), mesh_bem_doc::Surface_init)
        .def_prop_ro(
            "num_cells", [](const Surface& s) { return s.mesh->num_cells(); }, mesh_bem_doc::Surface_num_cells)
        .def_prop_ro(
            "num_nodes", [](const Surface& s) { return s.mesh->num_nodes(); }, mesh_bem_doc::Surface_num_nodes)
        .def_prop_ro(
            "num_edges", [](const Surface& s) { return s.topo->edges.size(); }, mesh_bem_doc::Surface_num_edges)
        .def_prop_ro(
            "closed", [](const Surface& s) { return s.topo->boundary_edges.empty(); }, mesh_bem_doc::Surface_closed)
        .def_prop_ro("edges",
                     [](const Surface& s) {
                         std::vector<int> e;
                         for (const auto& ed : s.topo->edges)
                         {
                             e.insert(e.end(), {ed[0], ed[1]});
                         }
                         return to_numpy(e, {s.topo->edges.size(), 2});
                     },
                     nb::rv_policy::move, mesh_bem_doc::Surface_edges)
        .def(
            "P0", [](const Surface& s, std::optional<std::vector<int>> cells) { return s.space(SpaceKind::P0, cells); },
            "cells"_a = nb::none(), "piecewise constants (on `cells`, default all)")
        .def(
            "P1", [](const Surface& s, std::optional<std::vector<int>> cells) { return s.space(SpaceKind::P1, cells); },
            "cells"_a = nb::none(), "continuous piecewise linears")
        .def(
            "RWG", [](const Surface& s, std::optional<std::vector<int>> cells) { return s.space(SpaceKind::RWG, cells); },
            "cells"_a = nb::none(),
            "Raviart-Thomas / RWG (div-conforming); the same dofs read as edge circulations are the "
            "curl-conforming Whitney space n x RWG");

    m.def(
        "assemble",
        [](const std::string& op, SpacePtr test, SpacePtr trial, cplx k, int singular_order) {
            return dense_to_numpy(assemble_dense(operator_kind_from_string(op), test, trial, k, quad_from(singular_order)));
        },
        "operator"_a, "test"_a, "trial"_a, "k"_a = cplx(0.0), "singular_order"_a = 0,
        "Dense Galerkin matrix (test dofs x trial dofs) of a boundary integral operator, k = 0: Laplace.");
    m.def(
        "assemble_hmatrix",
        [](const std::string& op, SpacePtr test, SpacePtr trial, cplx k, double eps, double eta, int leaf,
           int singular_order) {
            HMatrixOptions h;
            h.eps = eps;
            h.eta = eta;
            h.leaf_size = leaf;
            return assemble_hmatrix(operator_kind_from_string(op), test, trial, k, h, quad_from(singular_order));
        },
        "operator"_a, "test"_a, "trial"_a, "k"_a = cplx(0.0), "eps"_a = 1e-6, "eta"_a = 3.0, "leaf_size"_a = 32,
        "singular_order"_a = 0, "Compressed Galerkin matrix (H-matrix); see HMatrix.as_linear_operator().");

    m.def(
        "_mass", [](const Space& a, const Space& b, bool twisted) { return triplets_to_python(mass(a, b, twisted)); },
        "test"_a, "trial"_a, "twisted"_a = false);
    m.def(
        "_gradient_matrix", [](const Space& p1, const Space& rwg) { return triplets_to_python(gradient_matrix(p1, rwg)); },
        "p1"_a, "rwg"_a);
    m.def(
        "_divergence_matrix",
        [](const Space& rwg, const Space& p0) { return triplets_to_python(divergence_matrix(rwg, p0)); }, "rwg"_a,
        "p0"_a);
    m.def(
        "_surface_curl_matrices",
        [](const Space& p1, const Space& p0) {
            const auto C = surface_curl_matrices(p1, p0);
            return nb::make_tuple(triplets_to_python(C[0]), triplets_to_python(C[1]), triplets_to_python(C[2]));
        },
        "p1"_a, "p0"_a);
    m.def(
        "basis_integrals",
        [](const Space& s) {
            const auto v = basis_integrals(s);
            return to_numpy(v, {v.size()});
        },
        "space"_a, "<phi_i, 1> for a P0 or P1 space");
    m.def(
        "edge_circulations",
        [](const Space& rwg, nb::callable f, int order) {
            const auto v = edge_circulations(rwg, python_field(f), order);
            return to_numpy(v, {v.size()});
        },
        "rwg"_a, "field"_a, "order"_a = 4,
        "circulation of field(x: (n,3)) -> (n,3) along the edge of each RWG dof (n0 -> n1)");
    m.def(
        "normal_components",
        [](const Space& p0, nb::callable f) {
            const auto v = normal_components(p0, python_field(f));
            return to_numpy(v, {v.size()});
        },
        "p0"_a, "field"_a, "mean of field . n per cell (P0 coefficients)");
    m.def(
        "tangential_load",
        [](const Space& rwg, nb::callable f) {
            const auto v = tangential_load(rwg, python_field(f));
            return to_numpy(v, {v.size()});
        },
        "rwg"_a, "field"_a, "<field, f_j> for the RWG functions f_j (Galerkin load vector)");

    auto wrap_field_fn = [](FieldFn fn) {
        return nb::cpp_function([fn = std::move(fn)](nb::ndarray<double, nb::ndim<2>, nb::c_contig, nb::device::cpu> pts) {
            MESH_BEM_CHECK(pts.shape(1) == 3, "points must have shape (n, 3)");
            const size_t n = pts.shape(0);
            std::vector<cplx> out(3 * n);
            for (size_t i = 0; i < n; ++i)
            {
                const CVec3 h = fn(vec3(pts(i, 0), pts(i, 1), pts(i, 2)));
                out[3 * i + 0] = h[0];
                out[3 * i + 1] = h[1];
                out[3 * i + 2] = h[2];
            }
            return to_numpy(std::move(out), {n, 3});
        });
    };
    m.def(
        "loop_coil_field",
        [wrap_field_fn](std::tuple<double, double, double> center, std::tuple<double, double, double> axis,
                        double radius, cplx current) {
            return wrap_field_fn(loop_coil_field(vec3(std::get<0>(center), std::get<1>(center), std::get<2>(center)),
                                                 vec3(std::get<0>(axis), std::get<1>(axis), std::get<2>(axis)), radius,
                                                 current));
        },
        "center"_a, "axis"_a, "radius"_a, "current"_a = cplx(1.0),
        "Analytical magnetic field H(pts) [A/m] of a circular current loop (elliptic integrals).");
    m.def(
        "polygon_coil_field",
        [wrap_field_fn](nb::ndarray<double, nb::ndim<2>, nb::c_contig, nb::device::cpu> points, cplx current) {
            MESH_BEM_CHECK(points.shape(1) == 3 && points.shape(0) >= 3, "points must have shape (n >= 3, 3)");
            std::vector<Vec3> pts(points.shape(0));
            for (size_t i = 0; i < points.shape(0); ++i)
            {
                pts[i] = vec3(points(i, 0), points(i, 1), points(i, 2));
            }
            return wrap_field_fn(polygon_coil_field(std::move(pts), current));
        },
        "points"_a, "current"_a = cplx(1.0),
        "Biot–Savart magnetic field H(pts) [A/m] of a closed polygonal current loop.");
    m.def(
        "line_mesh_coil_field",
        [wrap_field_fn](const Mesh& line_mesh, cplx current) {
            return wrap_field_fn(line_mesh_coil_field(line_mesh, current));
        },
        "mesh"_a, "current"_a = cplx(1.0),
        "Biot–Savart magnetic field H(pts) [A/m] of all line (Seg2) cells in a mesh.");
    m.def(
        "handle_fields",
        [](const Space& rwg) {
            SurfaceCohomology coh;
            LoopClassification loops;
            const auto Z = handle_fields(rwg, &coh, &loops);
            std::vector<double> flat;
            for (const auto& z : Z)
            {
                flat.insert(flat.end(), z.begin(), z.end());
            }
            nb::dict d;
            d["genus"] = coh.genus;
            d["fields"] = to_numpy(flat, {Z.size(), size_t(rwg.ndofs)});
            auto chains = [&](const std::vector<Cochain>& c) {
                std::vector<double> f;
                for (const auto& z : c)
                {
                    f.insert(f.end(), z.value.begin(), z.value.end());
                }
                return to_numpy(f, {c.size(), rwg.topo->edges.size()});
            };
            d["inside_loops"] = chains(loops.inside_chains);
            d["outside_loops"] = chains(loops.outside_chains);
            return d;
        },
        "rwg"_a,
        "Cohomology of a closed surface: 'fields' (g x RWG dofs) the handle fields Z_a as edge circulations "
        "(closed, period 1 on inside-bounding loop a), 'inside_loops' / 'outside_loops' (g x edges) the "
        "classified loops as edge chains (Faraday's law along the outside loops).");
    m.def("wavenumber_from_k2", &wavenumber_from_k2, "k2"_a,
          "the root k of k^2 with Im k >= 0; a conductor: k = wavenumber_from_k2(-1j * omega * mu * sigma)");
}

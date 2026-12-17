// Python bindings of mesh_bem (nanobind), the extension module mesh_bem._core. Arrays go in and
// out as NumPy arrays (copies: meshes are small compared to the matrices, and copies keep
// ownership simple).
//
// Meshes: every function taking a mesh_bem.Mesh also takes a mesh_io.Mesh (converted with
// from_mesh_io: domains from the cell data dom_minus / dom_plus or region). Solutions give their
// results back as mesh_io.Mesh objects (to_mesh, evaluate_on), so they can be written with
// mesh_io, processed with mesh_proc and opened in mesh_viewer. mesh_io.Mesh is bound by the
// mesh_io module (imported on load) and shared through nanobind.
//
//   import mesh_bem
//   mesh = mesh_bem.icosphere(1.0, 3)
//   V = mesh_bem.assemble("single_layer", mesh, "P0", "P0")         # dense NumPy matrix
//   r = mesh_bem.eddy3d_hpsi(mesh, frequency=50, conductors=[dict(domain=1, sigma=5.8e7)],
//                          uniform_H=(0, 0, 1))
#include "docs.hpp"
#include <algorithm>
#include <mesh_bem/app/commands.hpp>
#include <mesh_bem/assembly/evaluator.hpp>
#include <mesh_bem/core/profile.hpp>
#include <mesh_bem/hmatrix/hmatrix.hpp>
#include <mesh_bem/io/time_series.hpp>
#include <mesh_bem/io/vtu.hpp>
#include <mesh_bem/kernel/kernels.hpp>
#include <mesh_bem/quadrature/rules.hpp>
#include <mesh_bem/drivers/eddy2d.hpp>
#include <mesh_bem/drivers/eddy3d_ephi.hpp>
#include <mesh_bem/drivers/eddy3d_hpsi.hpp>

#include <mesh.hpp>
#include <nb_numpy.hpp>

#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/complex.h>
#include <nanobind/stl/map.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/vector.h>

namespace nb = nanobind;
using namespace nb::literals;
using namespace mesh_tools::bem;

void bind_operators(nb::module_& m);       // operators.cpp: spaces, field data
void bind_building_blocks(nb::module_& m); // building_blocks.cpp: operators, compression, solvers

namespace
{

using mesh_tools::python::to_numpy;

Mesh mesh_from_arrays(nb::ndarray<double, nb::shape<-1, 3>, nb::c_contig, nb::device::cpu> nodes,
                      nb::ndarray<int, nb::ndim<2>, nb::c_contig, nb::device::cpu> cells,
                      nb::ndarray<int, nb::ndim<1>, nb::c_contig, nb::device::cpu> dom_minus,
                      nb::ndarray<int, nb::ndim<1>, nb::c_contig, nb::device::cpu> dom_plus, int dim)
{
    Mesh m;
    m.dim = dim;
    for (size_t i = 0; i < nodes.shape(0); ++i)
    {
        m.nodes.push_back(vec3(nodes(i, 0), nodes(i, 1), nodes(i, 2)));
    }
    const size_t nv = cells.shape(1);
    MESH_BEM_CHECK(nv >= 2 && nv <= 4, "cells must have 2 (segments), 3 (triangles) or 4 (quads) columns");
    for (size_t c = 0; c < cells.shape(0); ++c)
    {
        std::array<int, 4> v{-1, -1, -1, -1};
        int count = 0;
        for (size_t k = 0; k < nv; ++k)
        {
            v[k] = cells(c, k);
            count += v[k] >= 0;
        }
        const CellType t = count == 2 ? CellType::Seg2 : (count == 3 ? CellType::Tri3 : CellType::Quad4);
        m.add_cell(t, v, dom_minus(c), dom_plus(c));
    }
    m.validate();
    return m;
}

Fields fields_from_dict(const nb::dict& d, Field::Location loc)
{
    Fields f;
    for (auto [key, value] : d)
    {
        const std::string name = nb::cast<std::string>(key);
        auto arr = nb::cast<nb::ndarray<nb::numpy>>(value);
        const size_t n = arr.shape(0);
        const int nc = arr.ndim() > 1 ? int(arr.shape(1)) : 1;
        if (arr.dtype() == nb::dtype<std::complex<double>>())
        {
            auto a = nb::cast<nb::ndarray<std::complex<double>, nb::c_contig>>(value);
            std::vector<cplx> v(a.data(), a.data() + n * nc);
            f.push_back(loc == Field::Location::Node ? Field::node(name, v, nc) : Field::cell(name, v, nc));
        }
        else
        {
            auto a = nb::cast<nb::ndarray<double, nb::c_contig>>(value);
            std::vector<double> v(a.data(), a.data() + n * nc);
            f.push_back(loc == Field::Location::Node ? Field::node(name, v, nc) : Field::cell(name, v, nc));
        }
    }
    return f;
}

nb::dict fields_to_dict(const Fields& fields, Field::Location loc)
{
    nb::dict d;
    for (const auto& f : fields)
    {
        if (f.location != loc)
        {
            continue;
        }
        const size_t n = (f.is_complex ? f.complex.size() : f.real.size()) / f.ncomp;
        std::vector<size_t> shape = f.ncomp == 1 ? std::vector<size_t>{n} : std::vector<size_t>{n, size_t(f.ncomp)};
        if (f.is_complex)
        {
            d[f.name.c_str()] = to_numpy(f.complex, shape);
        }
        else
        {
            d[f.name.c_str()] = to_numpy(f.real, shape);
        }
    }
    return d;
}

std::shared_ptr<Mesh> share(const Mesh& m)
{
    return std::make_shared<Mesh>(m);
}

SolverOptions solver_options_from(const nb::dict& d)
{
    SolverOptions s;
    if (d.contains("hmatrix"))
    {
        s.hmatrix = nb::cast<bool>(d["hmatrix"]);
    }
    if (d.contains("aca_eps"))
    {
        s.hopt.eps = nb::cast<double>(d["aca_eps"]);
    }
    if (d.contains("eta"))
    {
        s.hopt.eta = nb::cast<double>(d["eta"]);
    }
    if (d.contains("tol"))
    {
        s.gopt.tol = nb::cast<double>(d["tol"]);
    }
    if (d.contains("verbose"))
    {
        s.verbose = nb::cast<bool>(d["verbose"]);
    }
    return s;
}

// ----------------------------------------------------------------------- solutions
// A solved problem: the full result (for evaluating fields later) plus its summary.
// `solution["key"]` reads the summary, so code using the former dict results still works.
struct PyEddy2DSolution
{
    std::shared_ptr<Mesh> mesh;
    Eddy2DScene cfg;
    Eddy2DSolution result;
};

// a solved transmission problem: the traces with the data needed to evaluate them
struct PyTransmissionSolution
{
    std::shared_ptr<Mesh> mesh;
    std::vector<TransmissionDomain> domains;
    std::vector<Excitation> excitations;
    TransmissionResult result;
};

struct PyEddySolution
{
    EddyScene cfg;
    EddySolution result;
};

std::vector<Vec3> points_from(nb::ndarray<double, nb::ndim<2>, nb::c_contig, nb::device::cpu> pts)
{
    MESH_BEM_CHECK(pts.shape(1) == 2 || pts.shape(1) == 3, "points must be an (n, 2) or (n, 3) array");
    std::vector<Vec3> out;
    for (size_t i = 0; i < pts.shape(0); ++i)
    {
        out.push_back(vec3(pts(i, 0), pts(i, 1), pts.shape(1) == 3 ? pts(i, 2) : 0.0));
    }
    return out;
}

// A copy of `target` with sampled fields added as point data.
mesh_tools::DynamicMesh with_point_data(const mesh_tools::DynamicMesh& target,
                                        std::vector<std::pair<std::string, std::vector<cplx>>> complex_fields,
                                        std::vector<int> domain)
{
    mesh_tools::DynamicMesh out = target;
    for (auto& [name, values] : complex_fields)
    {
        const size_t n = std::visit([](const auto& v) { return v.size() / 3; }, target.points);
        const size_t nc = n == 0 ? 1 : values.size() / n;
        out.point_data[name] = mesh_tools::Field{name, nc, std::move(values)};
    }
    out.point_data["domain"] = mesh_tools::Field{"domain", 1, std::vector<int32_t>(domain.begin(), domain.end())};
    return out;
}

std::vector<Vec3> mesh_points(const mesh_tools::DynamicMesh& m)
{
    std::vector<Vec3> pts;
    std::visit(
        [&](const auto& v) {
            for (size_t i = 0; i + 2 < v.size(); i += 3)
            {
                pts.push_back(vec3(double(v[i]), double(v[i + 1]), double(v[i + 2])));
            }
        },
        m.points);
    return pts;
}

std::vector<cplx> flatten(const std::vector<CVec3>& v)
{
    std::vector<cplx> flat;
    flat.reserve(3 * v.size());
    for (const auto& x : v)
    {
        flat.insert(flat.end(), {x[0], x[1], x[2]});
    }
    return flat;
}

Mesh mesh_from_io(const mesh_tools::DynamicMesh& m, const std::string& dom_minus, const std::string& dom_plus,
                  const std::string& region, int dim)
{
    MeshReadOptions o;
    o.dom_minus = dom_minus;
    o.dom_plus = dom_plus;
    o.region = region;
    o.dim = dim;
    return from_mesh_io(m, o);
}

nb::ndarray<nb::numpy, cplx> vectors_to_numpy(const std::vector<CVec3>& v)
{
    std::vector<cplx> flat;
    flat.reserve(3 * v.size());
    for (const auto& x : v)
    {
        flat.insert(flat.end(), {x[0], x[1], x[2]});
    }
    return to_numpy(flat, {v.size(), 3});
}

nb::dict summary2d(const PyEddy2DSolution& s)
{
    nb::dict out;
    nb::list conds;
    for (const auto& c : s.result.conductors)
    {
        nb::dict d;
        d["domain"] = c.domain;
        d["current"] = c.current;
        d["voltage_per_m"] = c.voltage;
        d["impedance_per_m"] = c.impedance;
        d["loss_W_per_m"] = c.power;
        conds.append(d);
    }
    out["conductors"] = conds;
    out["point_data"] = fields_to_dict(s.result.fields, Field::Location::Node);
    out["cell_data"] = fields_to_dict(s.result.fields, Field::Location::Cell);
    out["unknowns"] = s.result.traces.unknowns;
    return out;
}

nb::dict summary3d(const PyEddySolution& s)
{
    nb::dict out;
    nb::list conds;
    for (const auto& c : s.result.conductors)
    {
        nb::dict d;
        d["domain"] = c.domain;
        d["name"] = c.name;
        d["loss_W"] = c.power;
        conds.append(d);
    }
    out["conductors"] = conds;
    out["genus"] = s.result.genus;
    out["handle_currents"] = s.result.loop_currents;
    nb::list axes, hdom;
    for (size_t a = 0; a < s.result.loop_axes.size(); ++a)
    {
        const Vec3& x = s.result.loop_axes[a];
        axes.append(nb::make_tuple(x[0], x[1], x[2]));
        const int c = a < s.result.loop_conductor.size() ? s.result.loop_conductor[a] : -1;
        hdom.append(c >= 0 ? s.cfg.conductors[c].domain : -1);
    }
    out["handle_axes"] = axes;       // a positive handle current circulates counter-clockwise about it
    out["handle_domains"] = hdom;    // the conductor of each handle
    nb::list wl;
    for (const auto& w : s.result.wires)
    {
        nb::dict d;
        d["name"] = w.name;
        d["current"] = w.current;
        d["voltage"] = w.voltage;
        d["flux"] = w.flux;
        d["impedance"] = w.current != 0.0 ? w.voltage / w.current : cplx(0.0);
        wl.append(d);
    }
    out["wires"] = wl;
    out["unknowns"] = s.result.unknowns;
    out["surface"] = *s.result.surface;
    out["point_data"] = fields_to_dict(s.result.fields, Field::Location::Node);
    out["cell_data"] = fields_to_dict(s.result.fields, Field::Location::Cell);
    return out;
}

Eddy2DScene make_scene2d(double frequency, const std::vector<nb::dict>& conductors, std::tuple<double, double> uniform_B,
                         const std::vector<std::vector<double>>& line_currents, const std::vector<double>& air_mu_r,
                         double mu0)
{
    Eddy2DScene cfg;
    cfg.frequency = frequency;
    cfg.mu0 = mu0;
    for (const auto& c : conductors)
    {
        Conductor2D cd;
        cd.domain = nb::cast<int>(c["domain"]);
        cd.sigma = c.contains("sigma") ? nb::cast<double>(c["sigma"]) : cd.sigma;
        cd.mu_r = c.contains("mu_r") ? nb::cast<double>(c["mu_r"]) : 1.0;
        cd.name = c.contains("name") ? nb::cast<std::string>(c["name"]) : std::string();
        if (c.contains("voltage"))
        {
            MESH_BEM_CHECK(!c.contains("current"), "conductor: give current or voltage, not both");
            cd.drive = Conductor2D::Drive::Voltage;
            cd.value = nb::cast<std::complex<double>>(c["voltage"]);
        }
        else if (c.contains("current"))
        {
            cd.value = nb::cast<std::complex<double>>(c["current"]);
        }
        cfg.conductors.push_back(cd);
    }
    cfg.uniform_B = vec3(std::get<0>(uniform_B), std::get<1>(uniform_B), 0);
    for (const auto& lc : line_currents)
    {
        MESH_BEM_CHECK(lc.size() >= 3, "line current: (x, y, current[, domain])");
        cfg.line_currents.push_back({vec3(lc[0], lc[1], 0), lc[2], lc.size() > 3 ? int(lc[3]) : 0});
    }
    cfg.air_mu_r = air_mu_r;
    return cfg;
}

// transmission domains <-> dicts (id, alpha, k, floating_constant, constant, flux)
TransmissionDomain domain_from(const nb::dict& d)
{
    TransmissionDomain t;
    t.id = nb::cast<int>(d["id"]);
    t.alpha = d.contains("alpha") ? nb::cast<double>(d["alpha"]) : 1.0;
    t.k = d.contains("k") ? nb::cast<cplx>(d["k"]) : cplx(0);
    t.floating_constant = d.contains("floating_constant") && nb::cast<bool>(d["floating_constant"]);
    if (d.contains("constant") && !d["constant"].is_none())
    {
        t.constant = nb::cast<cplx>(d["constant"]);
    }
    t.flux = d.contains("flux") ? nb::cast<cplx>(d["flux"]) : cplx(0);
    return t;
}

nb::dict domain_dict(const TransmissionDomain& t)
{
    nb::dict d;
    d["id"] = t.id, d["alpha"] = t.alpha, d["k"] = t.k, d["floating_constant"] = t.floating_constant;
    d["constant"] = t.constant ? nb::cast(*t.constant) : nb::none();
    d["flux"] = t.flux;
    return d;
}

// a Python excitation dict(domain, u, grad) (u: points (n, 3) -> (n,), grad: -> (n, 3)) as an
// Excitation (calls Python per point: needs the GIL)
Excitation excitation_from(const nb::dict& d)
{
    Excitation e;
    e.domain = nb::cast<int>(d["domain"]);
    nb::callable u = nb::cast<nb::callable>(d["u"]), g = nb::cast<nb::callable>(d["grad"]);
    nb::module_ np = nb::module_::import_("numpy");
    auto point = [np](const Vec3& x) {
        return np.attr("array")(nb::make_tuple(nb::make_tuple(x[0], x[1], x[2])), "dtype"_a = np.attr("float64"));
    };
    e.u = [u, point, np](const Vec3& x) {
        return nb::cast<cplx>(np.attr("complex128")(np.attr("ravel")(u(point(x)))[nb::int_(0)]));
    };
    e.grad = [g, point, np](const Vec3& x) {
        nb::object v = np.attr("ravel")(np.attr("asarray")(g(point(x)), "dtype"_a = np.attr("complex128")));
        return CVec3{nb::cast<cplx>(v[nb::int_(0)]), nb::cast<cplx>(v[nb::int_(1)]), nb::cast<cplx>(v[nb::int_(2)])};
    };
    return e;
}

// an Excitation as a Python dict with batch callables
nb::dict excitation_dict(const Excitation& e)
{
    nb::dict d;
    d["domain"] = e.domain;
    d["u"] = nb::cpp_function([f = e.u](nb::ndarray<double, nb::ndim<2>, nb::c_contig, nb::device::cpu> pts) {
        const auto x = points_from(pts);
        std::vector<cplx> v(x.size());
        for (size_t i = 0; i < x.size(); ++i)
        {
            v[i] = f(x[i]);
        }
        return to_numpy(std::move(v), {x.size()});
    });
    d["grad"] = nb::cpp_function([f = e.grad](nb::ndarray<double, nb::ndim<2>, nb::c_contig, nb::device::cpu> pts) {
        const auto x = points_from(pts);
        std::vector<CVec3> v(x.size());
        for (size_t i = 0; i < x.size(); ++i)
        {
            v[i] = f(x[i]);
        }
        return vectors_to_numpy(v);
    });
    return d;
}

Vec3 vec3_from(const nb::handle& h)
{
    const auto v = nb::cast<std::vector<double>>(h);
    MESH_BEM_CHECK(v.size() == 3, "expected 3 components");
    return vec3(v[0], v[1], v[2]);
}

WireSpec wire_from(const nb::dict& d)
{
    WireSpec w;
    MESH_BEM_CHECK(d.contains("points"), "wire: needs 'points' ((n, 3) corners of the closed loop)");
    for (const auto& p : nb::cast<std::vector<std::vector<double>>>(nb::module_::import_("numpy").attr("asarray")(
             d["points"], "dtype"_a = "float64").attr("tolist")()))
    {
        MESH_BEM_CHECK(p.size() == 3, "wire: points must have shape (n, 3)");
        w.points.push_back(vec3(p[0], p[1], p[2]));
    }
    if (d.contains("voltage"))
    {
        w.voltage_driven = true;
        w.voltage = nb::cast<cplx>(d["voltage"]);
        MESH_BEM_CHECK(!d.contains("current"), "wire: give current or voltage, not both");
    }
    else
    {
        MESH_BEM_CHECK(d.contains("current"), "wire: give current or voltage");
        w.current = nb::cast<cplx>(d["current"]);
    }
    w.radius = d.contains("radius") ? nb::cast<double>(d["radius"]) : w.radius;
    w.resistance = d.contains("resistance") ? nb::cast<double>(d["resistance"]) : 0.0;
    w.name = d.contains("name") ? nb::cast<std::string>(d["name"]) : std::string();
    return w;
}

EddyScene make_scene(double frequency, const std::vector<nb::dict>& conductors,
                     std::tuple<double, double, double> uniform_H, const std::vector<std::vector<double>>& coils,
                     const std::vector<nb::dict>& wires, double mu0)
{
    EddyScene cfg;
    cfg.frequency = frequency;
    cfg.mu0 = mu0;
    for (const auto& c : conductors)
    {
        Conductor3D cd;
        cd.domain = nb::cast<int>(c["domain"]);
        cd.sigma = c.contains("sigma") ? nb::cast<double>(c["sigma"]) : cd.sigma;
        cd.mu_r = c.contains("mu_r") ? nb::cast<double>(c["mu_r"]) : 1.0;
        cd.impedance_bc = c.contains("impedance_bc") && nb::cast<bool>(c["impedance_bc"]);
        cd.name = c.contains("name") ? nb::cast<std::string>(c["name"]) : std::string();
        if (c.contains("current"))
        {
            cd.driven = true;
            cd.current = nb::cast<cplx>(c["current"]);
            cd.axis = c.contains("axis") ? vec3_from(c["axis"]) : cd.axis;
        }
        cfg.conductors.push_back(cd);
    }
    cfg.source_spec.uniform_H = CVec3{{std::get<0>(uniform_H), std::get<1>(uniform_H), std::get<2>(uniform_H)}};
    for (const auto& c : coils)
    {
        MESH_BEM_CHECK(c.size() >= 8, "coil: (cx, cy, cz, ax, ay, az, radius, current)");
        cfg.source_spec.coils.push_back({vec3(c[0], c[1], c[2]), vec3(c[3], c[4], c[5]), c[6], c[7]});
    }
    for (const auto& w : wires)
    {
        cfg.source_spec.wires.push_back(wire_from(w));
    }
    const bool driven =
        std::any_of(cfg.conductors.begin(), cfg.conductors.end(), [](const Conductor3D& c) { return c.driven; });
    MESH_BEM_CHECK(!cfg.source_spec.empty() || driven,
                   "EddyScene: give uniform_H, coils, wires or a conductor with a prescribed current");
    if (!cfg.source_spec.empty())
    {
        cfg.source = cfg.source_spec.field();
        cfg.source_potential = cfg.source_spec.potential();
    }
    return cfg;
}

// a scene field (H_s or A_s) at points: (n, 3) complex; zero if the scene has none
nb::ndarray<nb::numpy, cplx> scene_field(const FieldFn& f, nb::ndarray<double, nb::ndim<2>, nb::c_contig, nb::device::cpu> pts)
{
    const auto x = points_from(pts);
    std::vector<CVec3> v(x.size());
    if (f)
    {
        for (size_t i = 0; i < x.size(); ++i)
        {
            v[i] = f(x[i]);
        }
    }
    return vectors_to_numpy(v);
}

std::vector<cplx> cvector(nb::ndarray<const cplx, nb::ndim<1>, nb::c_contig, nb::device::cpu> a)
{
    return std::vector<cplx>(a.data(), a.data() + a.shape(0));
}

} // namespace

NB_MODULE(_core, m)
{
    // registers mesh_io.Mesh, which functions here take and return
    nb::module_::import_("mesh_io");

    namespace doc = mesh_bem_doc;
    m.doc() = doc::module;

    nb::enum_<CellType>(m, "CellType", doc::CellType)
        .value("Seg2", CellType::Seg2)
        .value("Tri3", CellType::Tri3)
        .value("Quad4", CellType::Quad4);

    nb::class_<Mesh>(m, "Mesh", doc::Mesh)
        .def(
            "__init__",
            [](Mesh* self, nb::ndarray<double, nb::shape<-1, 3>, nb::c_contig, nb::device::cpu> nodes,
               nb::ndarray<int, nb::ndim<2>, nb::c_contig, nb::device::cpu> cells,
               nb::ndarray<int, nb::ndim<1>, nb::c_contig, nb::device::cpu> dom_minus,
               nb::ndarray<int, nb::ndim<1>, nb::c_contig, nb::device::cpu> dom_plus,
               int dim) { new (self) Mesh(mesh_from_arrays(nodes, cells, dom_minus, dom_plus, dim)); },
            nb::arg("nodes"), nb::arg("cells"), nb::arg("dom_minus"), nb::arg("dom_plus"), nb::arg("dim") = 3,
            doc::Mesh_init_arrays)
        .def(
            "__init__",
            [](Mesh* self, const mesh_tools::DynamicMesh& mesh) {
                new (self) Mesh(mesh_from_io(mesh, "dom_minus", "dom_plus", "region", 0));
            },
            nb::arg("mesh"), doc::Mesh_init_io)
        .def(
            "to_mesh_io",
            [](const Mesh& mesh, const nb::dict& point_data, const nb::dict& cell_data) {
                Fields f = fields_from_dict(point_data, Field::Location::Node);
                const Fields c = fields_from_dict(cell_data, Field::Location::Cell);
                f.insert(f.end(), c.begin(), c.end());
                return to_mesh_io(mesh, f);
            },
            nb::arg("point_data") = nb::dict(), nb::arg("cell_data") = nb::dict(),
            nb::sig("def to_mesh_io(self, point_data: typing.Mapping[str, numpy.typing.ArrayLike] = {}, cell_data: "
                    "typing.Mapping[str, numpy.typing.ArrayLike] = {}) -> mesh_io.Mesh"),
            doc::Mesh_to_mesh_io)
        .def_ro("dim", &Mesh::dim, doc::Mesh_dim)
        .def_prop_ro("num_nodes", &Mesh::num_nodes, doc::Mesh_num_nodes)
        .def_prop_ro("num_cells", &Mesh::num_cells, doc::Mesh_num_cells)
        .def_prop_ro(
            "nodes",
            [](const Mesh& mesh) {
                std::vector<double> v;
                for (const auto& p : mesh.nodes)
                {
                    v.insert(v.end(), {p[0], p[1], p[2]});
                }
                return to_numpy(v, {mesh.num_nodes(), 3});
            },
            nb::rv_policy::move, doc::Mesh_nodes)
        .def_prop_ro(
            "cells",
            [](const Mesh& mesh) {
                std::vector<int> v;
                for (const auto& c : mesh.cells)
                {
                    v.insert(v.end(), c.begin(), c.end());
                }
                return to_numpy(v, {mesh.num_cells(), 4});
            },
            nb::rv_policy::move, doc::Mesh_cells)
        .def_prop_ro(
            "types",
            [](const Mesh& mesh) {
                std::vector<int> v;
                for (auto t : mesh.types)
                {
                    v.push_back(int(t));
                }
                return to_numpy(v, {mesh.num_cells()});
            },
            nb::rv_policy::move, doc::Mesh_types)
        .def_prop_ro(
            "dom_minus", [](const Mesh& mesh) { return to_numpy(mesh.dom_minus, {mesh.num_cells()}); },
            nb::rv_policy::move, doc::Mesh_dom_minus)
        .def_prop_ro(
            "dom_plus", [](const Mesh& mesh) { return to_numpy(mesh.dom_plus, {mesh.num_cells()}); },
            nb::rv_policy::move, doc::Mesh_dom_plus)
        .def("domains", &Mesh::domains, doc::Mesh_domains)
        .def("__repr__", [](const Mesh& mesh) {
            return "<mesh_bem.Mesh dim=" + std::to_string(mesh.dim) + " nodes=" + std::to_string(mesh.num_nodes()) +
                   " cells=" + std::to_string(mesh.num_cells()) + ">";
        });

    nb::implicitly_convertible<mesh_tools::DynamicMesh, Mesh>();

    // --------------------------------------------------------------- mesh functions
    m.def("from_mesh_io", &mesh_from_io, nb::arg("mesh"), nb::arg("dom_minus") = "dom_minus",
          nb::arg("dom_plus") = "dom_plus", nb::arg("region") = "region", nb::arg("dim") = 0,
          "a mesh_bem.Mesh from a mesh_io.Mesh: line cells (2D, z = 0) or triangles / quads (3D); the integer "
          "cell data `dom_minus` / `dom_plus` give the domain on each side (or `region` as dom_minus with "
          "dom_plus = 0); dim 0: 2 if all cells are lines in the z = 0 plane, else 3");
    m.def(
        "read_mesh",
        [](const std::string& path, const std::string& dom_minus, const std::string& dom_plus,
           const std::string& region) {
            MeshReadOptions o;
            o.dom_minus = dom_minus;
            o.dom_plus = dom_plus;
            o.region = region;
            return read_mesh(path, o);
        },
        nb::arg("path"), nb::arg("dom_minus") = "dom_minus", nb::arg("dom_plus") = "dom_plus",
        nb::arg("region") = "region", doc::read_mesh);
    m.def(
        "write_mesh",
        [](const std::string& path, const Mesh& mesh, const nb::dict& point_data, const nb::dict& cell_data,
           const std::string& format, bool compress) {
            Fields f = fields_from_dict(point_data, Field::Location::Node);
            const Fields c = fields_from_dict(cell_data, Field::Location::Cell);
            f.insert(f.end(), c.begin(), c.end());
            write_mesh(path, mesh, f, {format, compress});
        },
        nb::arg("path"), nb::arg("mesh"), nb::arg("point_data") = nb::dict(), nb::arg("cell_data") = nb::dict(),
        nb::arg("format") = "binary", nb::arg("compress") = false,
        nb::sig("def write_mesh(path: str, mesh: " BEM_MESH ", point_data: typing.Mapping[str, numpy.typing.ArrayLike] = {}, "
                "cell_data: typing.Mapping[str, numpy.typing.ArrayLike] = {}, format: str = 'binary', compress: bool = "
                "False) -> None"),
        doc::write_mesh);
    // generators, mesh operations, topology and cohomology: see the mesh_proc module
    // (mesh_proc.generate.*, merge, refine_uniform, surface_topology, surface_cohomology, ...)

    m.def(
        "space_info",
        [](const Mesh& mesh, const std::string& kind) {
            auto s = make_space(share(mesh), space_kind_from_string(kind));
            nb::dict d;
            d["ndofs"] = s->ndofs;
            d["parent_id"] = to_numpy(s->parent_id, {size_t(s->ndofs)});
            return d;
        },
        nb::arg("mesh"), nb::arg("kind"), "dof count and dof -> node / edge / cell id");

    // ------------------------------------------- operator-level API (operators.cpp)
    bind_operators(m);
    // ------------------------------- building blocks: operators, solvers (building_blocks.cpp)
    bind_building_blocks(m);

    // --------------------------------------------------------------- solvers
    nb::class_<PyEddy2DSolution>(m, "Eddy2DSolution", doc::Eddy2DSolution)
        .def("__getitem__",
             [](const PyEddy2DSolution& s, const std::string& key) -> nb::object {
                 nb::dict summary = summary2d(s);
                 return nb::object(summary[key.c_str()]);
             },
             nb::sig("def __getitem__(self, key: str, /) -> typing.Any"), doc::Eddy3DSolution_getitem)
        .def_prop_ro("summary", &summary2d, nb::for_getter(nb::sig("def summary(self, /) -> dict[str, typing.Any]")),
                     doc::Eddy2DSolution_summary)
        .def(
            "fields",
            [](const PyEddy2DSolution& s, nb::ndarray<double, nb::ndim<2>, nb::c_contig, nb::device::cpu> pts) {
                const auto points = points_from(pts);
                const FieldSample2D f = sample_eddy2d(s.result, s.mesh, s.cfg, points);
                nb::dict d;
                d["domain"] = to_numpy(f.domain, {points.size()});
                d["A"] = to_numpy(f.A, {points.size()});
                d["J"] = to_numpy(f.J, {points.size()});
                d["Bx"] = to_numpy(f.Bx, {points.size()});
                d["By"] = to_numpy(f.By, {points.size()});
                return d;
            },
            nb::arg("points"),
            nb::sig("def fields(self, points: numpy.typing.ArrayLike) -> dict[str, numpy.typing.NDArray[typing.Any]]"),
            doc::Eddy2DSolution_fields)
        .def(
            "coil",
            [](const PyEddy2DSolution& s, std::tuple<double, double> go, std::tuple<double, double> back) {
                const CoilSignal2D c = eddy2d_coil(s.result, s.mesh, s.cfg, vec3(std::get<0>(go), std::get<1>(go), 0),
                                                   vec3(std::get<0>(back), std::get<1>(back), 0));
                nb::dict d;
                d["flux_per_m"] = c.flux;
                d["emf_per_m"] = c.emf;
                return d;
            },
            nb::arg("go"), nb::arg("back"),
            nb::sig("def coil(self, go: tuple[float, float], back: tuple[float, float]) -> dict[str, complex]"),
            doc::Eddy2DSolution_coil)
        .def(
            "to_mesh", [](const PyEddy2DSolution& s) { return to_mesh_io(*s.mesh, s.result.fields); },
            doc::Eddy2DSolution_to_mesh)
        .def(
            "evaluate_on",
            [](const PyEddy2DSolution& s, const mesh_tools::DynamicMesh& target) {
                const FieldSample2D f = sample_eddy2d(s.result, s.mesh, s.cfg, mesh_points(target));
                std::vector<cplx> B;
                B.reserve(3 * f.Bx.size());
                for (size_t i = 0; i < f.Bx.size(); ++i)
                {
                    B.insert(B.end(), {f.Bx[i], f.By[i], cplx(0)});
                }
                return with_point_data(target, {{"A", f.A}, {"J", f.J}, {"B", std::move(B)}}, f.domain);
            },
            nb::arg("mesh"),
            doc::Eddy2DSolution_evaluate_on)
        .def_static(
            "from_traces",
            [](const Eddy2DScene& scene, const PyTransmissionSolution& t) {
                PyEddy2DSolution s;
                s.mesh = t.mesh;
                s.cfg = scene;
                s.result.traces = t.result;
                s.result.domains = t.domains;
                s.result.excitations = eddy2d_excitations(scene); // compiled, for the evaluation
                finalize_eddy2d(s.result, *s.mesh, scene);
                return s;
            },
            nb::arg("scene"), nb::arg("traces"),
            "A 2D eddy current solution from the TransmissionSolution a driver computed for the scene: "
            "conductor currents, voltages, impedances, losses and the output fields.");

    nb::class_<Eddy2DScene>(m, "Eddy2DScene",
                            "The physical setup of a 2D eddy current problem: frequency, mu0, conductors (per domain: "
                            "sigma, mu_r, current or voltage per metre, name), sources (uniform field, line currents) "
                            "and optional mu_r of the air domains.")
        .def(
            "__init__",
            [](Eddy2DScene* self, double frequency, const std::vector<nb::dict>& conductors,
               std::tuple<double, double> uniform_B, const std::vector<std::vector<double>>& line_currents,
               const std::vector<double>& air_mu_r, double mu0) {
                new (self) Eddy2DScene(make_scene2d(frequency, conductors, uniform_B, line_currents, air_mu_r, mu0));
            },
            nb::arg("frequency"), nb::arg("conductors"), nb::arg("uniform_B") = std::make_tuple(0.0, 0.0),
            nb::arg("line_currents") = std::vector<std::vector<double>>{}, nb::arg("air_mu_r") = std::vector<double>{},
            nb::arg("mu0") = mu0,
            nb::sig("def __init__(self, frequency: float, conductors: " BEM_DICTS
                    ", uniform_B: tuple[float, float] = (0.0, 0.0), line_currents: typing.Sequence[typing.Sequence["
                    "float]] = [], air_mu_r: typing.Sequence[float] = [], mu0: float = 1.2566370614359173e-06) -> None"))
        .def_ro("frequency", &Eddy2DScene::frequency)
        .def_ro("mu0", &Eddy2DScene::mu0)
        .def_ro("air_mu_r", &Eddy2DScene::air_mu_r)
        .def_prop_ro("omega", [](const Eddy2DScene& s) { return 2 * pi * s.frequency; })
        .def_prop_ro(
            "conductors",
            [](const Eddy2DScene& s) {
                nb::list out;
                for (const auto& c : s.conductors)
                {
                    nb::dict d;
                    d["domain"] = c.domain, d["sigma"] = c.sigma, d["mu_r"] = c.mu_r, d["name"] = c.name;
                    d["voltage_driven"] = c.drive == Conductor2D::Drive::Voltage;
                    d["value"] = c.value; // current [A] or voltage per metre [V/m]
                    out.append(d);
                }
                return out;
            },
            "the conductors as dicts (domain, sigma, mu_r, name, voltage_driven, value: current [A] or voltage [V/m])")
        .def(
            "excitations",
            [](const Eddy2DScene& s) {
                nb::list out;
                for (const auto& e : eddy2d_excitations(s))
                {
                    out.append(excitation_dict(e));
                }
                return out;
            },
            "the sources as incident fields A_inc of the transmission problem: dicts (domain, u, grad) with "
            "u(points (n, 3)) -> (n,) and grad(points) -> (n, 3)");

    nb::class_<PyTransmissionSolution>(m, "TransmissionSolution",
                                       "The traces of a solved scalar transmission problem on the skeleton (u in P1, "
                                       "lambda = alpha dn u in P0 with the mesh normal, one constant per domain), with "
                                       "the domains and incident fields needed to evaluate it.")
        .def_static(
            "from_traces",
            [](const Mesh& mesh, SpacePtr p1, SpacePtr p0, const std::vector<nb::dict>& domains,
               const std::vector<nb::dict>& excitations, nb::ndarray<const cplx, nb::ndim<1>, nb::c_contig> u,
               nb::ndarray<const cplx, nb::ndim<1>, nb::c_contig> lam, const std::vector<cplx>& constants,
               int unknowns, int iterations) {
                MESH_BEM_CHECK(p1->kind == SpaceKind::P1 && p0->kind == SpaceKind::P0,
                               "TransmissionSolution.from_traces: P1 and P0 spaces of the skeleton");
                MESH_BEM_CHECK(int(u.shape(0)) == p1->ndofs && int(lam.shape(0)) == p0->ndofs,
                               "TransmissionSolution.from_traces: u per P1 dof, lam per P0 dof");
                MESH_BEM_CHECK(constants.size() == domains.size(), "TransmissionSolution.from_traces: one constant per domain");
                PyTransmissionSolution s;
                s.mesh = std::const_pointer_cast<Mesh>(p1->mesh);
                (void)mesh;
                for (const auto& d : domains)
                {
                    s.domains.push_back(domain_from(d));
                    s.result.domain_ids.push_back(s.domains.back().id);
                }
                for (const auto& e : excitations)
                {
                    s.excitations.push_back(excitation_from(e));
                }
                s.result.p1 = p1, s.result.p0 = p0;
                s.result.u.assign(u.data(), u.data() + u.shape(0));
                s.result.lambda.assign(lam.data(), lam.data() + lam.shape(0));
                s.result.constants = constants;
                s.result.unknowns = unknowns, s.result.iterations = iterations;
                return s;
            },
            nb::arg("mesh"), nb::arg("p1"), nb::arg("p0"), nb::arg("domains"), nb::arg("excitations"), nb::arg("u"),
            nb::arg("lam"), nb::arg("constants"), nb::arg("unknowns") = 0, nb::arg("iterations") = 0,
            "A solution from the traces a driver computed (p1, p0: the skeleton spaces, on the mesh of p1).")
        .def_prop_ro("u", [](const PyTransmissionSolution& s) { return to_numpy(s.result.u, {s.result.u.size()}); },
                     nb::rv_policy::move, "the Dirichlet trace (P1)")
        .def_prop_ro(
            "lam", [](const PyTransmissionSolution& s) { return to_numpy(s.result.lambda, {s.result.lambda.size()}); },
            nb::rv_policy::move, "alpha dn u (P0, mesh normal)")
        .def_prop_ro("constants", [](const PyTransmissionSolution& s) { return s.result.constants; },
                     "the constant of each domain (0 if it has none)")
        .def_prop_ro(
            "domains",
            [](const PyTransmissionSolution& s) {
                nb::list out;
                for (const auto& d : s.domains)
                {
                    out.append(domain_dict(d));
                }
                return out;
            })
        .def_prop_ro("p1", [](const PyTransmissionSolution& s) { return s.result.p1; })
        .def_prop_ro("p0", [](const PyTransmissionSolution& s) { return s.result.p0; })
        .def_prop_ro("unknowns", [](const PyTransmissionSolution& s) { return s.result.unknowns; })
        .def_prop_ro("iterations", [](const PyTransmissionSolution& s) { return s.result.iterations; })
        .def(
            "evaluate",
            [](const PyTransmissionSolution& s, int domain,
               nb::ndarray<double, nb::ndim<2>, nb::c_contig, nb::device::cpu> pts) {
                const auto v = evaluate_in_domain(s.result, s.mesh, s.domains, s.excitations, domain, points_from(pts));
                return to_numpy(v, {v.size()});
            },
            nb::arg("domain"), nb::arg("points"),
            "u at points inside `domain` (representation formula + incident field + constant)")
        .def(
            "gradient",
            [](const PyTransmissionSolution& s, int domain,
               nb::ndarray<double, nb::ndim<2>, nb::c_contig, nb::device::cpu> pts) {
                return vectors_to_numpy(
                    evaluate_gradient_in_domain(s.result, s.mesh, s.domains, s.excitations, domain, points_from(pts)));
            },
            nb::arg("domain"), nb::arg("points"), "grad u at points inside `domain` (2D meshes)")
        .def(
            "to_mesh",
            [](const PyTransmissionSolution& s) { return to_mesh_io(*s.mesh, trace_fields(s.result, "u", "flux")); },
            "the skeleton with u (point data) and flux = alpha dn u (cell data) as a mesh_io.Mesh");

    nb::class_<PyEddySolution>(m, "EddySolution", doc::Eddy3DSolution)
        .def("__getitem__",
             [](const PyEddySolution& s, const std::string& key) -> nb::object {
                 nb::dict summary = summary3d(s);
                 return nb::object(summary[key.c_str()]);
             },
             nb::sig("def __getitem__(self, key: str, /) -> typing.Any"), doc::Eddy3DSolution_getitem)
        .def_prop_ro("summary", &summary3d, nb::for_getter(nb::sig("def summary(self, /) -> dict[str, typing.Any]")),
                     doc::Eddy3DSolution_summary)
        .def_prop_ro(
            "spaces",
            [](const PyEddySolution& s) {
                nb::dict d;
                nb::list rwg;
                for (const auto& R : s.result.rwg)
                {
                    rwg.append(R);
                }
                d["rwg"] = rwg;
                d["p0"] = s.result.p0;
                d["p1"] = s.result.p1;
                d["mesh"] = to_mesh_io(*s.result.surface, {});
                return d;
            },
            "the spaces of the traces: rwg (one per conductor), p0, p1, and the surface as a mesh_io.Mesh")
        .def_prop_ro(
            "coefficients",
            [](const PyEddySolution& s) {
                const auto& r = s.result;
                nb::dict d;
                d["e"] = to_numpy(r.e, {r.e.size()});
                d["psi"] = to_numpy(r.psi, {r.psi.size()});
                d["q"] = to_numpy(r.q, {r.q.size()});
                d["h"] = to_numpy(r.h, {r.h.size()});
                d["hs"] = to_numpy(r.hs, {r.hs.size()});
                d["loop_currents"] = to_numpy(r.loop_currents, {r.loop_currents.size()});
                return d;
            },
            nb::rv_policy::move,
            nb::for_getter(nb::sig("def coefficients(self, /) -> dict[str, numpy.typing.NDArray[numpy.complex128]]")),
            doc::Eddy3DSolution_coefficients)
        .def(
            "fields",
            [](const PyEddySolution& s, nb::ndarray<double, nb::ndim<2>, nb::c_contig, nb::device::cpu> pts,
               const std::string& part) {
                const auto points = points_from(pts);
                const FieldSample3D f = sample_fields(s.result, s.cfg, points, field_part_from_string(part));
                nb::dict d;
                d["domain"] = to_numpy(f.domain, {points.size()});
                d["H"] = vectors_to_numpy(f.H);
                d["B"] = vectors_to_numpy(f.B);
                d["A"] = vectors_to_numpy(f.A);
                d["E"] = vectors_to_numpy(f.E);
                d["J"] = vectors_to_numpy(f.J);
                return d;
            },
            nb::arg("points"), nb::arg("part") = "total",
            nb::sig("def fields(self, points: numpy.typing.ArrayLike, part: str = 'total') -> dict[str, "
                    "numpy.typing.NDArray[typing.Any]]"),
            doc::Eddy3DSolution_fields)
        .def(
            "coil",
            [](const PyEddySolution& s, nb::ndarray<double, nb::ndim<2>, nb::c_contig, nb::device::cpu> loop,
               int points_per_segment) {
                const CoilSignal c = coil_signal(s.result, s.cfg, points_from(loop), points_per_segment);
                nb::dict d;
                d["flux_source"] = c.flux_source;
                d["flux_reaction"] = c.flux_reaction;
                d["flux"] = c.flux;
                d["emf"] = c.emf;
                return d;
            },
            nb::arg("loop"), nb::arg("points_per_segment") = 4,
            nb::sig("def coil(self, loop: numpy.typing.ArrayLike, points_per_segment: int = 4) -> dict[str, complex]"),
            doc::Eddy3DSolution_coil)
        .def(
            "coil_circle",
            [](const PyEddySolution& s, std::tuple<double, double, double> c, std::tuple<double, double, double> a,
               double radius, int corners) {
                const CoilSignal sig =
                    coil_signal(s.result, s.cfg,
                                circle_polygon(vec3(std::get<0>(c), std::get<1>(c), std::get<2>(c)),
                                               vec3(std::get<0>(a), std::get<1>(a), std::get<2>(a)), radius, corners));
                nb::dict d;
                d["flux_source"] = sig.flux_source;
                d["flux_reaction"] = sig.flux_reaction;
                d["flux"] = sig.flux;
                d["emf"] = sig.emf;
                return d;
            },
            nb::arg("center"), nb::arg("axis"), nb::arg("radius"), nb::arg("corners") = 128,
            nb::sig("def coil_circle(self, center: tuple[float, float, float], axis: tuple[float, float, float], radius: "
                    "float, corners: int = 128) -> dict[str, complex]"),
            doc::Eddy3DSolution_coil_circle)
        .def(
            "save", [](const PyEddySolution& s, const std::string& path) { save_solution(path, s.result, s.cfg); },
            nb::arg("path"), doc::Eddy3DSolution_save)
        .def(
            "to_mesh",
            [](const PyEddySolution& s) { return to_mesh_io(*s.result.surface, solution_state(s.result, s.cfg)); },
            doc::Eddy3DSolution_to_mesh)
        .def(
            "evaluate_on",
            [](const PyEddySolution& s, const mesh_tools::DynamicMesh& target, const std::string& part) {
                const FieldSample3D f = sample_fields(s.result, s.cfg, mesh_points(target), field_part_from_string(part));
                return with_point_data(target,
                                       {{"H", flatten(f.H)},
                                        {"B", flatten(f.B)},
                                        {"A", flatten(f.A)},
                                        {"E", flatten(f.E)},
                                        {"J", flatten(f.J)}},
                                       f.domain);
            },
            nb::arg("mesh"), nb::arg("part") = "total", doc::Eddy3DSolution_evaluate_on);

    nb::class_<EddyScene>(m, "EddyScene",
                          "The physical setup of a 3D eddy current problem: frequency, mu0, conductors (per "
                          "domain: sigma, mu_r, impedance_bc, current/axis for a driven ring, name) and sources "
                          "(uniform field, circular coils, wires with prescribed current or voltage).")
        .def(
            "__init__",
            [](EddyScene* self, double frequency, const std::vector<nb::dict>& conductors,
               std::tuple<double, double, double> uniform_H, const std::vector<std::vector<double>>& coils,
               const std::vector<nb::dict>& wires, double mu0) {
                new (self) EddyScene(make_scene(frequency, conductors, uniform_H, coils, wires, mu0));
            },
            nb::arg("frequency"), nb::arg("conductors"), nb::arg("uniform_H") = std::make_tuple(0.0, 0.0, 0.0),
            nb::arg("coils") = std::vector<std::vector<double>>{}, nb::arg("wires") = std::vector<nb::dict>{},
            nb::arg("mu0") = mu0,
            nb::sig("def __init__(self, frequency: float, conductors: " BEM_DICTS
                    ", uniform_H: tuple[float, float, float] = (0.0, 0.0, 0.0), coils: typing.Sequence[typing.Sequence["
                    "float]] = [], wires: " BEM_DICTS " = [], mu0: float = 1.2566370614359173e-06) -> None"))
        .def_ro("frequency", &EddyScene::frequency)
        .def_ro("mu0", &EddyScene::mu0)
        .def_prop_ro("omega", [](const EddyScene& s) { return 2 * pi * s.frequency; })
        .def_prop_ro(
            "conductors",
            [](const EddyScene& s) {
                nb::list out;
                for (const auto& c : s.conductors)
                {
                    nb::dict d;
                    d["domain"] = c.domain, d["sigma"] = c.sigma, d["mu_r"] = c.mu_r, d["impedance_bc"] = c.impedance_bc;
                    d["name"] = c.name, d["driven"] = c.driven, d["current"] = c.current;
                    d["axis"] = nb::make_tuple(c.axis[0], c.axis[1], c.axis[2]);
                    out.append(d);
                }
                return out;
            },
            "the conductors as dicts (domain, sigma, mu_r, impedance_bc, name, driven, current, axis)")
        .def_prop_ro("has_source", [](const EddyScene& s) { return bool(s.source); })
        .def_prop_ro(
            "wires",
            [](const EddyScene& s) {
                nb::list out;
                for (const auto& w : s.source_spec.wires)
                {
                    nb::dict d;
                    d["voltage_driven"] = w.voltage_driven, d["current"] = w.current, d["name"] = w.name;
                    d["voltage"] = w.voltage, d["resistance"] = w.resistance, d["radius"] = w.radius;
                    std::vector<double> flat;
                    for (const Vec3& x : w.points)
                    {
                        flat.insert(flat.end(), {x[0], x[1], x[2]});
                    }
                    d["points"] = to_numpy(std::move(flat), {w.points.size(), 3});
                    out.append(d);
                }
                return out;
            },
            "the wires as dicts (points (n, 3), current, voltage_driven, voltage, resistance, radius, name)")
        .def(
            "with_wire_currents",
            [](const EddyScene& s, const std::vector<cplx>& currents) {
                MESH_BEM_CHECK(currents.size() == s.source_spec.wires.size(),
                               "with_wire_currents: one current per wire");
                EddyScene out = s;
                for (size_t i = 0; i < currents.size(); ++i)
                {
                    out.source_spec.wires[i].current = currents[i];
                }
                out.source = out.source_spec.field();
                out.source_potential = out.source_spec.potential();
                return out;
            },
            nb::arg("currents"),
            "a copy of the scene whose wires carry these currents (voltage-driven ones included): the source "
            "parts for superposition, and the scene of a solution with solved wire currents")
        .def(
            "wire_inductance",
            [](const EddyScene& s) {
                const auto L = wire_inductance(s.source_spec.wires, s.mu0);
                std::vector<double> flat;
                for (const auto& row : L)
                {
                    flat.insert(flat.end(), row.begin(), row.end());
                }
                return to_numpy(std::move(flat), {L.size(), L.size()});
            },
            "inductance matrix [H] of the wires among themselves (Neumann, thin-wire self terms; the scene's mu0)")
        .def(
            "H_source", [](const EddyScene& s, nb::ndarray<double, nb::ndim<2>, nb::c_contig, nb::device::cpu> p) {
                return scene_field(s.source, p);
            },
            nb::arg("points"), "the source field H_s [A/m] at points (n, 3)")
        .def(
            "A_source", [](const EddyScene& s, nb::ndarray<double, nb::ndim<2>, nb::c_contig, nb::device::cpu> p) {
                return scene_field(s.source_potential, p);
            },
            nb::arg("points"), "its vector potential A_s with curl A_s = H_s (no mu0) at points (n, 3)");

    m.def(
        "_solution_from_traces",
        [](const EddyScene& scene, const std::vector<SpacePtr>& rwg, SpacePtr p0, SpacePtr p1,
           nb::ndarray<const cplx, nb::ndim<1>, nb::c_contig, nb::device::cpu> e,
           nb::ndarray<const cplx, nb::ndim<1>, nb::c_contig, nb::device::cpu> h,
           nb::ndarray<const cplx, nb::ndim<1>, nb::c_contig, nb::device::cpu> hs,
           nb::ndarray<const cplx, nb::ndim<1>, nb::c_contig, nb::device::cpu> qs,
           nb::ndarray<const cplx, nb::ndim<1>, nb::c_contig, nb::device::cpu> psi,
           nb::ndarray<const cplx, nb::ndim<1>, nb::c_contig, nb::device::cpu> loop_currents,
           const std::vector<std::tuple<double, double, double>>& loop_axes, const std::vector<int>& loop_conductor,
           int unknowns, int iterations, const std::vector<nb::dict>& wires) {
            MESH_BEM_CHECK(!rwg.empty() && rwg.size() == scene.conductors.size(),
                           "EddySolution.from_traces: one RWG space per conductor");
            PyEddySolution s;
            s.cfg = scene;
            EddySolution& r = s.result;
            r.surface = std::const_pointer_cast<Mesh>(rwg[0]->mesh);
            r.p0 = p0, r.p1 = p1, r.rwg = rwg;
            int off = 0;
            for (const auto& R : rwg)
            {
                MESH_BEM_CHECK(R->mesh == rwg[0]->mesh && R->kind == SpaceKind::RWG,
                               "EddySolution.from_traces: RWG spaces on one surface");
                r.rwg_offset.push_back(off);
                off += R->ndofs;
            }
            MESH_BEM_CHECK(int(e.shape(0)) == off && int(h.shape(0)) == off && int(hs.shape(0)) == off,
                           "EddySolution.from_traces: e, h, hs need one value per RWG dof (all conductors)");
            MESH_BEM_CHECK(int(qs.shape(0)) == p0->ndofs, "EddySolution.from_traces: qs needs one value per cell");
            r.e = cvector(e), r.h = cvector(h), r.psi = cvector(psi), r.loop_currents = cvector(loop_currents);
            r.genus = int(r.loop_currents.size());
            for (const auto& [x, y, z] : loop_axes)
            {
                r.loop_axes.push_back(vec3(x, y, z));
            }
            r.loop_conductor = loop_conductor;
            r.omega = 2 * pi * scene.frequency;
            r.mu0 = scene.mu0;
            r.unknowns = unknowns, r.iterations = iterations;
            for (const auto& d : wires)
            {
                WireResult3D w;
                w.name = d.contains("name") ? nb::cast<std::string>(d["name"]) : std::string();
                w.current = nb::cast<cplx>(d["current"]);
                w.flux = nb::cast<cplx>(d["flux"]);
                w.voltage = nb::cast<cplx>(d["voltage"]);
                r.wires.push_back(w);
            }
            finalize_solution(r, scene, cvector(hs), cvector(qs));
            return s;
        },
        nb::arg("scene"), nb::arg("rwg"), nb::arg("p0"), nb::arg("p1"), nb::arg("e"), nb::arg("h"), nb::arg("hs"),
        nb::arg("qs"), nb::arg("psi"), nb::arg("loop_currents"), nb::arg("loop_axes"), nb::arg("loop_conductor"),
        nb::arg("unknowns"), nb::arg("iterations"), nb::arg("wires") = std::vector<nb::dict>{});

    nb::module_ cpp = m.def_submodule("cpp_drivers", "The C++ drivers (same steps as the Python drivers, compiled).");
    cpp.def(
        "transmission_stf",
        [](const Mesh& mesh, const std::vector<nb::dict>& domains, const std::vector<nb::dict>& excitations,
           const nb::dict& solver) {
            PyTransmissionSolution s;
            s.mesh = share(mesh);
            for (const auto& d : domains)
            {
                s.domains.push_back(domain_from(d));
            }
            for (const auto& e : excitations)
            {
                s.excitations.push_back(excitation_from(e));
            }
            // the excitations may call Python: no GIL release
            s.result = transmission_stf(s.mesh, s.domains, s.excitations, {solver_options_from(solver)});
            return s;
        },
        nb::arg("mesh"), nb::arg("domains"), nb::arg("excitations"), nb::arg("solver") = nb::dict(),
        nb::sig("def transmission_stf(mesh: " BEM_MESH ", domains: " BEM_DICTS ", excitations: " BEM_DICTS
                ", solver: " BEM_OPTS " = {}) -> TransmissionSolution"),
        "The single-trace driver in C++ (drivers/transmission_stf.cpp).");
    cpp.def(
        "eddy2d",
        [](const Mesh& mesh, const Eddy2DScene& scene, const nb::dict& solver) {
            PyEddy2DSolution s;
            s.mesh = share(mesh);
            s.cfg = scene;
            const SolverOptions so = solver_options_from(solver);
            {
                nb::gil_scoped_release release;
                s.result = eddy2d(s.mesh, scene, {so});
            }
            return s;
        },
        nb::arg("mesh"), nb::arg("scene"), nb::arg("solver") = nb::dict(),
        nb::sig("def eddy2d(mesh: " BEM_MESH ", scene: Eddy2DScene, solver: " BEM_OPTS " = {}) -> Eddy2DSolution"),
        "The 2D eddy current driver in C++ (drivers/eddy2d.cpp).");
    cpp.def(
        "eddy3d_hpsi",
        [](const Mesh& mesh, const EddyScene& scene, const nb::dict& solver, double loop_offset) {
            HPsiOptions opt;
            opt.solver = solver_options_from(solver);
            opt.loop_offset = loop_offset;
            PyEddySolution s;
            {
                nb::gil_scoped_release release;
                s.result = eddy3d_hpsi(mesh, scene, opt);
            }
            s.cfg = with_solved_wire_currents(scene, s.result); // field evaluation with the solved currents
            return s;
        },
        nb::arg("mesh"), nb::arg("scene"), nb::arg("solver") = nb::dict(), nb::arg("loop_offset") = 0.01,
        nb::sig("def eddy3d_hpsi(mesh: " BEM_MESH ", scene: EddyScene, solver: " BEM_OPTS
                " = {}, loop_offset: float = 0.01) -> EddySolution"),
        "The H-psi driver in C++ (drivers/eddy3d_hpsi.cpp).");
    cpp.def(
        "eddy3d_ephi",
        [](const Mesh& mesh, const EddyScene& scene, const nb::dict& solver) {
            EPhiOptions opt;
            opt.solver = solver_options_from(solver);
            PyEddySolution s;
            {
                nb::gil_scoped_release release;
                s.result = eddy3d_ephi(mesh, scene, opt);
            }
            s.cfg = scene;
            return s;
        },
        nb::arg("mesh"), nb::arg("scene"), nb::arg("solver") = nb::dict(),
        nb::sig("def eddy3d_ephi(mesh: " BEM_MESH ", scene: EddyScene, solver: " BEM_OPTS " = {}) -> EddySolution"),
        "The E-phi driver in C++ (drivers/eddy3d_ephi.cpp).");

    m.def(
        "graded_gauss",
        [](int n, int levels, double sigma) {
            const auto& r = quad::graded_gauss(n, levels, sigma);
            return nb::make_tuple(to_numpy(r.x, {r.x.size()}), to_numpy(r.w, {r.w.size()}));
        },
        nb::arg("n"), nb::arg("levels"), nb::arg("sigma") = 0.15,
        "(x, w) of a Gauss rule on [0, 1] geometrically graded towards x = 0 (levels of n points, ratio sigma).");

    m.def(
        "load_solution",
        [](const std::string& path) {
            auto [r, cfg] = load_solution(path);
            return PyEddySolution{std::move(cfg), std::move(r)};
        },
        nb::arg("path"), "a solution written by EddySolution.save / the command line drivers");
    m.def(
        "load_solution",
        [](const mesh_tools::DynamicMesh& mesh) {
            auto [surface, fields] = from_mesh_io_with_fields(mesh);
            auto [r, cfg] = load_solution(std::move(surface), fields);
            return PyEddySolution{std::move(cfg), std::move(r)};
        },
        nb::arg("mesh"), "a solution as a mesh_io.Mesh (EddySolution.to_mesh, or read from a saved file)");

    m.def(
        "run_command",
        [](const std::string& command, const std::map<std::string, std::vector<std::string>>& options) {
            return app::run_command(command, options);
        },
        nb::arg("command"), nb::arg("options"), "the command line tool: returns the JSON summary");
    m.def("help", &app::help, nb::arg("command") = "", doc::help);

    m.def(
        "time_series",
        [](const std::string& input, const std::string& prefix, int steps, int periods, double frequency) {
            TimeSeriesOptions o;
            o.steps_per_period = steps;
            o.periods = periods;
            o.frequency = frequency;
            return time_series(input, prefix, o);
        },
        nb::arg("input"), nb::arg("prefix"), nb::arg("steps") = 24, nb::arg("periods") = 1, nb::arg("frequency") = 0.0,
        "complex fields -> time steps Re(u exp(i omega t)): prefix_NNNN.vtu + prefix.pvd, or one Exodus II "
        "file if `prefix` ends in .exo; returns the files");
    m.def("profile_report", &profile::report, doc::profile_report);
    m.def("profile_reset", &profile::reset, doc::profile_reset);
    m.def("memory_mb", [] { return std::make_tuple(profile::current_rss_mb(), profile::peak_rss_mb()); }, doc::memory_mb);

    nb::register_exception_translator([](const std::exception_ptr& p, void*) {
        try
        {
            std::rethrow_exception(p);
        }
        catch (const mesh_tools::bem::Error& e)
        {
            PyErr_SetString(PyExc_RuntimeError, e.what());
        }
    });
}

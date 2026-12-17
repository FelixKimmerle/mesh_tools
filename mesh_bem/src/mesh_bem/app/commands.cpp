#include "commands.hpp"

#include <mesh_bem/core/profile.hpp>
#include <mesh_bem/io/json.hpp>
#include <mesh_bem/io/time_series.hpp>
#include <mesh_bem/io/vtu.hpp>
#include <mesh_bem/kernel/kernels.hpp>
#include <mesh_bem/mesh/generators.hpp>
#include <mesh_bem/solver/eddy2d.hpp>
#include <mesh_bem/drivers/eddy3d_ephi.hpp>
#include <mesh_bem/drivers/eddy3d_hpsi.hpp>
#include <mesh_bem/topology/cohomology.hpp>

#include <cstdio>
#include <filesystem>
#include <mesh_bem/core/omp.hpp>
#include <set>
#include <sstream>

namespace mesh_tools::bem::app
{

// --------------------------------------------------------------------- option helpers

Options parse_command_line(int argc, const char* const* argv, int first)
{
    Options o;
    for (int i = first; i < argc; ++i)
    {
        std::string a = argv[i];
        if (a.rfind("--", 0) == 0)
        {
            a = a.substr(2);
            const auto eq = a.find('=');
            if (eq != std::string::npos)
            {
                o[a.substr(0, eq)].push_back(a.substr(eq + 1));
            }
            else if (i + 1 < argc && std::string(argv[i + 1]).rfind("--", 0) != 0)
            {
                o[a].push_back(argv[++i]);
            }
            else
            {
                o[a].push_back("true"); // a flag
            }
        }
        else
        {
            o["_positional"].push_back(a);
        }
    }
    return o;
}

Options options_from_json_file(const std::string& path)
{
    const json::Value v = json::parse_file(path);
    MESH_BEM_CHECK(v.type == json::Value::Type::Object, "config file must contain a JSON object");
    Options o;
    for (const auto& [k, val] : v.object)
    {
        if (val.type == json::Value::Type::Array)
        {
            for (const auto& e : val.array)
            {
                o[k].push_back(e.to_text());
            }
        }
        else
        {
            o[k].push_back(val.to_text());
        }
    }
    return o;
}

namespace
{

struct Opts
{
    const Options& o;
    std::set<std::string> used;

    bool has(const std::string& k)
    {
        used.insert(k);
        return o.count(k) > 0;
    }
    std::string str(const std::string& k, const std::string& fallback = "")
    {
        return has(k) ? o.at(k).back() : fallback;
    }
    std::string required(const std::string& k)
    {
        MESH_BEM_CHECK(has(k), "missing option --" + k);
        return o.at(k).back();
    }
    double num(const std::string& k, double fallback)
    {
        return has(k) ? std::stod(o.at(k).back()) : fallback;
    }
    int integer(const std::string& k, int fallback)
    {
        return has(k) ? std::stoi(o.at(k).back()) : fallback;
    }
    bool flag(const std::string& k)
    {
        return has(k) && o.at(k).back() != "false" && o.at(k).back() != "0";
    }
    std::vector<std::string> all(const std::string& k)
    {
        return has(k) ? o.at(k) : std::vector<std::string>{};
    }
    void check_unused()
    {
        for (const auto& [k, v] : o)
        {
            MESH_BEM_CHECK(k == "_positional" || k == "command" || used.count(k), "unknown option --" + k);
        }
    }
};

std::vector<double> numbers(const std::string& s)
{
    std::vector<double> r;
    std::stringstream ss(s);
    std::string item;
    while (std::getline(ss, item, ','))
    {
        r.push_back(std::stod(item));
    }
    return r;
}

Vec3 vec3_of(const std::string& s)
{
    const auto v = numbers(s);
    MESH_BEM_CHECK(v.size() == 2 || v.size() == 3, "expected a vector 'x,y[,z]', got '" + s + "'");
    return vec3(v[0], v[1], v.size() == 3 ? v[2] : 0.0);
}

// "key=value,key=value" (values may not contain commas)
std::map<std::string, std::string> key_values(const std::string& s)
{
    std::map<std::string, std::string> r;
    std::stringstream ss(s);
    std::string item;
    while (std::getline(ss, item, ','))
    {
        const auto eq = item.find('=');
        MESH_BEM_CHECK(eq != std::string::npos, "expected key=value in '" + s + "'");
        r[item.substr(0, eq)] = item.substr(eq + 1);
    }
    return r;
}

double kv_num(const std::map<std::string, std::string>& kv, const std::string& k, double fallback)
{
    auto it = kv.find(k);
    return it == kv.end() ? fallback : std::stod(it->second);
}

SolverOptions solver_options(Opts& op)
{
    SolverOptions s;
    s.hmatrix = op.flag("hmatrix");
    s.hopt.eps = op.num("aca-eps", 1e-6);
    s.hopt.eta = op.num("eta", 2.0);
    s.hopt.leaf_size = op.integer("leaf-size", 32);
    s.gopt.tol = op.num("tol", 1e-8);
    s.preconditioner = op.str("preconditioner", s.preconditioner);
    s.gopt.restart = op.integer("restart", 200);
    s.gopt.max_iter = op.integer("max-iter", 2000);
    s.verbose = op.flag("verbose");
    s.quad.singular = op.integer("quad-singular", s.quad.singular);
    s.quad.near = op.integer("quad-near", s.quad.near);
    s.quad.mid = op.integer("quad-mid", s.quad.mid);
    s.quad.far = op.integer("quad-far", s.quad.far);
    return s;
}

MeshReadOptions read_options(Opts& op)
{
    MeshReadOptions r;
    r.dom_minus = op.str("dom-minus-field", r.dom_minus);
    r.dom_plus = op.str("dom-plus-field", r.dom_plus);
    r.region = op.str("region-field", r.region);
    r.default_minus = op.integer("default-inside", r.default_minus);
    r.default_plus = op.integer("default-outside", r.default_plus);
    return r;
}

MeshWriteOptions write_options(Opts& op)
{
    MeshWriteOptions w;
    w.format = op.str("format", w.format);
    w.compress = op.flag("compress");
    return w;
}

void add_magnitudes(Fields& f)
{
    Fields extra;
    for (const auto& field : f)
    {
        if (!field.is_complex)
        {
            continue;
        }
        const size_t n = field.complex.size() / field.ncomp;
        std::vector<double> mag(n, 0.0);
        for (size_t i = 0; i < n; ++i)
        {
            double s = 0;
            for (int c = 0; c < field.ncomp; ++c)
            {
                s += std::norm(field.complex[i * field.ncomp + c]);
            }
            mag[i] = std::sqrt(s);
        }
        Field m = field.location == Field::Location::Node ? Field::node(field.name + "_abs", mag)
                                                          : Field::cell(field.name + "_abs", mag);
        extra.push_back(std::move(m));
    }
    f.insert(f.end(), extra.begin(), extra.end());
}

void write_complex(json::Writer& w, const std::string& key, cplx z)
{
    w.key(key).begin_array().value(z.real()).value(z.imag()).end_array();
}

std::string finish(json::Writer& w, Opts& op)
{
    if (op.flag("profile"))
    {
        w.key("profile").raw(profile::report_json());
        std::fprintf(stderr, "%s", profile::report().c_str());
    }
    w.end_object();
    return w.str();
}

// --------------------------------------------------------------------- commands

std::string cmd_info(Opts& op)
{
    std::string path = op.str("mesh");
    if (path.empty() && op.o.count("_positional") && op.o.at("_positional").size() > 1)
    {
        path = op.o.at("_positional")[1];
    }
    MESH_BEM_CHECK(!path.empty(), "info: give a mesh (--mesh file.vtu)");
    const Mesh m = read_mesh(path, read_options(op));
    const Topology t = build_topology(m);
    const auto comps = component_info(m, t);
    json::Writer w;
    w.begin_object();
    w.field("mesh", path).field("dim", double(m.dim)).field("nodes", double(m.num_nodes()));
    int ns = 0, nt = 0, nq = 0;
    for (auto ty : m.types)
    {
        ns += ty == CellType::Seg2;
        nt += ty == CellType::Tri3;
        nq += ty == CellType::Quad4;
    }
    w.key("cells").begin_object().field("segments", double(ns)).field("triangles", double(nt));
    w.field("quads", double(nq)).end_object();
    w.field("consistently_oriented", t.consistently_oriented);
    w.field("boundary_edges", double(t.boundary_edges.size()));
    w.field("nonmanifold_edges", double(t.nonmanifold_edges.size()));
    w.begin_array("domains");
    for (int d : m.domains())
    {
        w.begin_object().field("id", double(d)).field("cells", double(m.boundary_of(d).size()));
        w.field("enclosed_measure", enclosed_volume(m, d)).end_object();
    }
    w.end_array();
    w.begin_array("components");
    for (const auto& c : comps)
    {
        w.begin_object().field("cells", double(c.cells)).field("closed", c.closed);
        w.field("euler", double(c.euler)).field("genus", double(c.genus)).end_object();
    }
    w.end_array();
    return finish(w, op);
}

std::string cmd_generate(Opts& op)
{
    const std::string shape = op.required("shape");
    const std::string out = op.str("out", shape + ".vtu");
    const Vec3 center = op.has("center") ? vec3_of(op.str("center")) : Vec3{};
    const int inside = op.integer("inside", 1), outside = op.integer("outside", 0);
    Mesh m;
    if (shape == "sphere")
    {
        m = gen::icosphere(op.num("radius", 1.0), op.integer("level", 3), center, inside, outside);
    }
    else if (shape == "cubesphere")
    {
        m = gen::cubesphere(op.num("radius", 1.0), op.integer("n", 8), op.flag("mixed"), center, inside, outside);
    }
    else if (shape == "torus")
    {
        m = gen::torus(op.num("R", 1.0), op.num("r", 0.25), op.integer("nu", 32), op.integer("nv", 12),
                       !op.flag("quads"), center, inside, outside);
    }
    else if (shape == "box")
    {
        const Vec3 size = op.has("size") ? vec3_of(op.str("size")) : vec3(1, 1, 1);
        const int n = op.integer("n", 4);
        m = gen::box(center - 0.5 * size, center + 0.5 * size, n, n, n, op.flag("triangles"), inside, outside);
    }
    else if (shape == "circle")
    {
        m = gen::circle(op.num("radius", 1.0), op.integer("n", 64), center, inside, outside);
    }
    else if (shape == "annulus")
    {
        const int n = op.integer("n", 64);
        const double ro = op.num("radius", 1.0), ri = op.num("inner-radius", 0.5);
        m = gen::annulus(ro, ri, n, std::max(8, int(n * ri / ro)), center, inside, outside, op.integer("hole", 2));
    }
    else if (shape == "rectangle")
    {
        const Vec3 size = op.has("size") ? vec3_of(op.str("size")) : vec3(1, 1, 0);
        const int n = op.integer("n", 16);
        m = gen::rectangle(center - 0.5 * size, center + 0.5 * size, n, n, inside, outside);
    }
    else
    {
        throw Error("generate: unknown shape '" + shape + "' (sphere cubesphere torus box circle annulus rectangle)");
    }
    for (const auto& other : op.all("merge"))
    {
        m = merge(m, read_mesh(other));
    }
    write_mesh(out, m, {}, write_options(op));
    json::Writer w;
    w.begin_object().field("written", out).field("nodes", double(m.num_nodes())).field("cells", double(m.num_cells()));
    return finish(w, op);
}

std::string cmd_transmission(Opts& op)
{
    auto mesh = std::make_shared<Mesh>(read_mesh(op.required("mesh"), read_options(op)));
    std::vector<TransmissionDomain> doms;
    std::set<int> listed;
    for (const auto& s : op.all("domain"))
    {
        const auto kv = key_values(s);
        TransmissionDomain d;
        d.id = int(kv_num(kv, "id", 0));
        d.alpha = kv_num(kv, "alpha", 1.0);
        d.k = cplx(kv_num(kv, "k", 0.0), kv_num(kv, "k_im", 0.0));
        doms.push_back(d);
        listed.insert(d.id);
    }
    for (int d : mesh->domains())
    {
        if (!listed.count(d))
        {
            doms.push_back({.id = d});
        }
    }
    const int src = op.integer("source-domain", 0);
    cplx ksrc = 0;
    for (const auto& d : doms)
    {
        if (d.id == src)
        {
            ksrc = d.k;
        }
    }
    std::vector<Excitation> ex;
    if (op.has("uniform")) // u_inc = g . x
    {
        const Vec3 g = vec3_of(op.str("uniform"));
        ex.push_back({src, [g](const Vec3& x) { return cplx(dot(g, x)); },
                      [g](const Vec3&) { return CVec3{{g[0], g[1], g[2]}}; }});
    }
    for (const auto& s : op.all("point-source")) // fundamental solution of the source domain
    {
        const Vec3 p = vec3_of(s);
        const bool d2 = mesh->dim == 2;
        // built once (the 2D kernel tabulates its Bessel functions on construction)
        const Helmholtz2 helmholtz2 = d2 && ksrc != 0.0 ? Helmholtz2(ksrc) : Helmholtz2();
        const Helmholtz3 helmholtz3(ksrc);
        ex.push_back({src,
                      [p, ksrc, d2, helmholtz2, helmholtz3](const Vec3& x) {
                          const double r = norm(x - p);
                          cplx G, dG;
                          if (d2)
                          {
                              if (ksrc == 0.0)
                              {
                                  return cplx(-std::log(r) / (2 * pi));
                              }
                              helmholtz2.eval(r, G, dG);
                              return G;
                          }
                          if (ksrc == 0.0)
                          {
                              return cplx(1.0 / (4 * pi * r));
                          }
                          helmholtz3.eval(r, G, dG);
                          return G;
                      },
                      [p, ksrc, d2, helmholtz2, helmholtz3](const Vec3& x) {
                          const Vec3 dvec = x - p;
                          const double r = norm(dvec);
                          cplx f;
                          if (ksrc == 0.0)
                          {
                              f = d2 ? cplx(-1.0 / (2 * pi * r * r)) : cplx(-1.0 / (4 * pi * r * r * r));
                          }
                          else
                          {
                              cplx G;
                              if (d2)
                              {
                                  helmholtz2.eval(r, G, f);
                              }
                              else
                              {
                                  helmholtz3.eval(r, G, f);
                              }
                          }
                          return CVec3{{f * dvec[0], f * dvec[1], f * dvec[2]}};
                      }});
    }
    MESH_BEM_CHECK(!ex.empty(), "transmission: give an excitation (--uniform g or --point-source x,y,z)");
    const auto r = solve_transmission(mesh, doms, ex, solver_options(op));
    Fields f = trace_fields(r, "u", "flux");
    add_magnitudes(f);
    const std::string out = op.str("out", "transmission.vtu");
    write_mesh(out, *mesh, f, write_options(op));
    json::Writer w;
    w.begin_object().field("written", out).field("unknowns", double(r.unknowns));
    w.field("assembly_seconds", r.assembly_seconds).field("solve_seconds", r.solve_seconds);
    w.field("gmres_iterations", double(r.iterations));
    return finish(w, op);
}

std::string cmd_eddy2d(Opts& op)
{
    auto mesh = std::make_shared<Mesh>(read_mesh(op.required("mesh"), read_options(op)));
    Eddy2DConfig cfg;
    cfg.frequency = op.num("frequency", 50.0);
    for (const auto& s : op.all("conductor"))
    {
        const auto kv = key_values(s);
        Conductor2D c;
        c.domain = int(kv_num(kv, "domain", 1));
        c.sigma = kv_num(kv, "sigma", 5.8e7);
        c.mu_r = kv_num(kv, "mu_r", 1.0);
        if (kv.count("voltage"))
        {
            c.drive = Conductor2D::Drive::Voltage;
            c.value = cplx(kv_num(kv, "voltage", 0), kv_num(kv, "voltage_im", 0));
        }
        else
        {
            c.value = cplx(kv_num(kv, "current", 0), kv_num(kv, "current_im", 0));
        }
        c.name = kv.count("name") ? kv.at("name") : "conductor " + std::to_string(c.domain);
        cfg.conductors.push_back(c);
    }
    MESH_BEM_CHECK(!cfg.conductors.empty(), "eddy2d: give at least one --conductor domain=..,sigma=..");
    if (op.has("uniform-B"))
    {
        cfg.uniform_B = vec3_of(op.str("uniform-B"));
    }
    for (const auto& s : op.all("line-current"))
    {
        const auto v = numbers(s);
        MESH_BEM_CHECK(v.size() >= 3, "--line-current x,y,I[,I_im[,domain]]");
        cfg.line_currents.push_back(
            {vec3(v[0], v[1], 0), cplx(v[2], v.size() > 3 ? v[3] : 0.0), v.size() > 4 ? int(v[4]) : 0});
    }
    cfg.solver = solver_options(op);
    const auto r = solve_eddy2d(mesh, cfg);
    Fields f = r.fields;
    add_magnitudes(f);
    f.push_back(Field::global("mesh_bem_frequency", std::vector<double>{cfg.frequency}));
    const std::string out = op.str("out", "eddy2d.vtu");
    write_mesh(out, *mesh, f, write_options(op));

    json::Writer w;
    w.begin_object()
        .field("written", out)
        .field("frequency", cfg.frequency)
        .field("unknowns", double(r.traces.unknowns));
    w.begin_array("conductors");
    for (const auto& c : r.conductors)
    {
        w.begin_object().field("domain", double(c.domain)).field("name", c.name);
        write_complex(w, "current", c.current);
        write_complex(w, "voltage_per_m", c.voltage);
        write_complex(w, "impedance_per_m", c.impedance);
        w.field("resistance_per_m", c.impedance.real());
        w.field("inductance_per_m", c.impedance.imag() / r.omega);
        w.field("loss_W_per_m", c.power).end_object();
    }
    w.end_array();

    // optional: A and J on a grid of the plane (for looking at the current distribution)
    if (op.has("grid"))
    {
        const auto box = numbers(op.required("grid-box")); // x0,y0,x1,y1
        MESH_BEM_CHECK(box.size() == 4, "--grid-box x0,y0,x1,y1");
        const int n = op.integer("grid-n", 80);
        Mesh g;
        g.dim = 3;
        std::vector<Vec3> pts;
        for (int j = 0; j <= n; ++j)
        {
            for (int i = 0; i <= n; ++i)
            {
                const Vec3 p = vec3(box[0] + (box[2] - box[0]) * i / n, box[1] + (box[3] - box[1]) * j / n, 0);
                g.nodes.push_back(p);
                pts.push_back(p);
            }
        }
        for (int j = 0; j < n; ++j)
        {
            for (int i = 0; i < n; ++i)
            {
                const int a = j * (n + 1) + i;
                g.add_cell(CellType::Quad4, {a, a + 1, a + n + 2, a + n + 1}, 1, 0);
            }
        }
        const auto s = sample_eddy2d(r, mesh, cfg, pts);
        std::vector<double> dom(s.domain.begin(), s.domain.end());
        Fields gf = {Field::node("A", s.A), Field::node("J", s.J), Field::node("domain", dom)};
        add_magnitudes(gf);
        gf.push_back(Field::global("mesh_bem_frequency", std::vector<double>{cfg.frequency}));
        write_mesh(op.str("grid"), g, gf, write_options(op));
        w.field("grid_written", op.str("grid"));
    }
    return finish(w, op);
}

void write_vector(json::Writer& w, const std::string& key, const CVec3& v)
{
    w.key(key).begin_array();
    for (int d = 0; d < 3; ++d)
    {
        w.begin_array().value(v[d].real()).value(v[d].imag()).end_array();
    }
    w.end_array();
}

CoilSpec coil_spec(const std::string& s)
{
    const auto v = numbers(s);
    MESH_BEM_CHECK(v.size() >= 8, "--coil cx,cy,cz,ax,ay,az,radius,current[,current_im]");
    return {vec3(v[0], v[1], v[2]), vec3(v[3], v[4], v[5]), v[6], cplx(v[7], v.size() > 8 ? v[8] : 0.0)};
}

// --probe, --receiver and --field-grid: evaluation of a solved (or loaded) 3D result
void eddy3d_postprocess(Opts& op, const EddySolution& r, const EddyScene& cfg, json::Writer& w)
{
    if (op.has("probe"))
    {
        std::vector<Vec3> pts;
        for (const auto& s : op.all("probe"))
        {
            pts.push_back(vec3_of(s));
        }
        const FieldSample3D sample = sample_fields(r, cfg, pts);
        w.begin_array("probes");
        for (size_t i = 0; i < pts.size(); ++i)
        {
            w.begin_object().key("x").begin_array().value(pts[i][0]).value(pts[i][1]).value(pts[i][2]).end_array();
            w.field("domain", double(sample.domain[i]));
            write_vector(w, "H", sample.H[i]);
            write_vector(w, "B", sample.B[i]);
            if (sample.domain[i] == cfg.air_domain)
            {
                write_vector(w, "A", sample.A[i]);
            }
            else
            {
                write_vector(w, "E", sample.E[i]);
                write_vector(w, "J", sample.J[i]);
            }
            w.end_object();
        }
        w.end_array();
    }
    if (op.has("receiver"))
    {
        w.begin_array("receivers");
        for (const auto& s : op.all("receiver"))
        {
            const auto v = numbers(s);
            MESH_BEM_CHECK(v.size() >= 7, "--receiver cx,cy,cz,ax,ay,az,radius[,corners]");
            const int corners = v.size() > 7 ? int(v[7]) : 128;
            const CoilSignal sig =
                coil_signal(r, cfg, circle_polygon(vec3(v[0], v[1], v[2]), vec3(v[3], v[4], v[5]), v[6], corners));
            w.begin_object().field("receiver", s);
            write_complex(w, "flux_source_Wb", sig.flux_source);
            write_complex(w, "flux_reaction_Wb", sig.flux_reaction);
            write_complex(w, "flux_Wb", sig.flux);
            write_complex(w, "emf_V", sig.emf);
            w.end_object();
        }
        w.end_array();
    }
    if (op.has("field-grid"))
    {
        // a planar grid: origin + i/n u + j/n v
        const Vec3 origin = vec3_of(op.required("grid-origin"));
        const Vec3 u = vec3_of(op.required("grid-u")), v = vec3_of(op.required("grid-v"));
        const int n = op.integer("grid-n", 60);
        Mesh grid;
        grid.dim = 3;
        std::vector<Vec3> pts;
        for (int j = 0; j <= n; ++j)
        {
            for (int i = 0; i <= n; ++i)
            {
                const Vec3 p = origin + (double(i) / n) * u + (double(j) / n) * v;
                grid.nodes.push_back(p);
                pts.push_back(p);
            }
        }
        for (int j = 0; j < n; ++j)
        {
            for (int i = 0; i < n; ++i)
            {
                const int c = j * (n + 1) + i;
                grid.add_cell(CellType::Quad4, {c, c + 1, c + n + 2, c + n + 1}, 1, 0);
            }
        }
        const FieldSample3D sample = sample_fields(r, cfg, pts);
        auto flat = [](const std::vector<CVec3>& vs) {
            std::vector<cplx> out;
            for (const auto& x : vs)
            {
                out.insert(out.end(), {x[0], x[1], x[2]});
            }
            return out;
        };
        Fields gf = {Field::node("H", flat(sample.H), 3),
                     Field::node("B", flat(sample.B), 3),
                     Field::node("A", flat(sample.A), 3),
                     Field::node("E", flat(sample.E), 3),
                     Field::node("J", flat(sample.J), 3),
                     Field::node("domain", std::vector<double>(sample.domain.begin(), sample.domain.end()))};
        add_magnitudes(gf);
        gf.push_back(Field::global("mesh_bem_frequency", std::vector<double>{cfg.frequency}));
        write_mesh(op.str("field-grid"), grid, gf, write_options(op));
        w.field("field_grid_written", op.str("field-grid"));
    }
}

std::string cmd_eddy3d(Opts& op)
{
    const Mesh mesh = read_mesh(op.required("mesh"), read_options(op));
    EddyScene cfg;
    cfg.frequency = op.num("frequency", 50.0);
    for (const auto& s : op.all("conductor"))
    {
        const auto kv = key_values(s);
        Conductor3D c;
        c.domain = int(kv_num(kv, "domain", 1));
        c.sigma = kv_num(kv, "sigma", 5.8e7);
        c.mu_r = kv_num(kv, "mu_r", 1.0);
        c.impedance_bc = kv_num(kv, "impedance", 0.0) != 0.0;
        c.name = kv.count("name") ? kv.at("name") : "conductor " + std::to_string(c.domain);
        cfg.conductors.push_back(c);
    }
    MESH_BEM_CHECK(!cfg.conductors.empty(), "eddy3d: give at least one --conductor domain=..,sigma=..");
    cfg.air_domain = op.integer("air-domain", 0);
    if (op.has("uniform-H"))
    {
        const Vec3 h = vec3_of(op.str("uniform-H"));
        cfg.source_spec.uniform_H = CVec3{{h[0], h[1], h[2]}};
    }
    for (const auto& s : op.all("coil"))
    {
        cfg.source_spec.coils.push_back(coil_spec(s));
    }
    MESH_BEM_CHECK(!cfg.source_spec.empty(), "eddy3d: give a source (--uniform-H hx,hy,hz or --coil ...)");
    cfg.source = cfg.source_spec.field();
    cfg.source_potential = cfg.source_spec.potential();
    // the driver: H-psi (scalar potential in the air, default) or E-phi (E-based BEM-BEM coupling)
    const std::string formulation = op.str("formulation", "hpsi");
    EddySolution r;
    if (formulation == "hpsi")
    {
        HPsiOptions opt;
        opt.solver = solver_options(op);
        r = eddy3d_hpsi(mesh, cfg, opt);
    }
    else if (formulation == "ephi")
    {
        EPhiOptions opt;
        opt.solver = solver_options(op);
        r = eddy3d_ephi(mesh, cfg, opt);
    }
    else
    {
        throw Error("eddy3d: --formulation hpsi or ephi, not '" + formulation + "'");
    }
    add_magnitudes(r.fields);
    const std::string out = op.str("out", "eddy3d.vtu");
    // the result file is self-contained: `mesh_bem evaluate --result out.vtu` works on it later
    save_solution(out, r, cfg, write_options(op));

    json::Writer w;
    w.begin_object().field("written", out).field("formulation", formulation).field("frequency", cfg.frequency);
    w.field("unknowns", double(r.unknowns));
    w.field("genus", double(r.genus))
        .field("assembly_seconds", r.assembly_seconds)
        .field("solve_seconds", r.solve_seconds)
        .field("gmres_iterations", double(r.iterations));
    w.begin_array("conductors");
    for (const auto& c : r.conductors)
    {
        w.begin_object().field("domain", double(c.domain)).field("name", c.name).field("loss_W", c.power).end_object();
    }
    w.end_array();
    w.begin_array("handle_currents");
    for (const auto& I : r.loop_currents)
    {
        w.begin_array().value(I.real()).value(I.imag()).end_array();
    }
    w.end_array();
    eddy3d_postprocess(op, r, cfg, w);
    return finish(w, op);
}

std::string cmd_time_series(Opts& op)
{
    TimeSeriesOptions o;
    o.steps_per_period = op.integer("steps", 24);
    o.periods = op.integer("periods", 1);
    o.frequency = op.num("frequency", 0.0);
    o.format = op.str("format", o.format);
    const std::string input = op.required("in");
    const std::string prefix = op.str("out", std::filesystem::path(input).replace_extension("").string() + "_t");
    const auto files = time_series(input, prefix, o);
    json::Writer w;
    w.begin_object().field("collection", files.back()).field("steps", double(o.steps_per_period * o.periods));
    return finish(w, op);
}

std::string cmd_evaluate(Opts& op)
{
    const std::string path = op.required("result");
    const auto [r, cfg] = load_solution(path);
    json::Writer w;
    w.begin_object().field("result", path).field("frequency", cfg.frequency).field("genus", double(r.genus));
    eddy3d_postprocess(op, r, cfg, w);
    return finish(w, op);
}

} // namespace

std::string run_command(const std::string& command, const Options& options)
{
    Opts op{options, {}};
    if (op.has("threads"))
    {
        omp_set_num_threads(op.integer("threads", 1));
    }
    if (op.flag("profile"))
    {
        profile::reset();
    }
    std::string result;
    if (command == "info")
    {
        result = cmd_info(op);
    }
    else if (command == "generate")
    {
        result = cmd_generate(op);
    }
    else if (command == "transmission")
    {
        result = cmd_transmission(op);
    }
    else if (command == "eddy2d")
    {
        result = cmd_eddy2d(op);
    }
    else if (command == "eddy3d")
    {
        result = cmd_eddy3d(op);
    }
    else if (command == "evaluate")
    {
        result = cmd_evaluate(op);
    }
    else if (command == "time-series")
    {
        result = cmd_time_series(op);
    }
    else
    {
        throw Error("unknown command '" + command + "'\n" + help());
    }
    op.check_unused();
    return result;
}

std::string help(const std::string& command)
{
    (void)command;
    return R"(mesh_bem - boundary element methods (mesh_tools), command line

usage: mesh_bem <command> [--option value ...]
       mesh_bem run config.json          (options as a JSON object, "command": "<command>")

commands:
  info          --mesh m.vtu                       mesh statistics, domains, topology (genus)
  generate      --shape sphere|cubesphere|torus|box|circle|annulus|rectangle --out m.vtu
                [--radius r --level l --n n --R R --r r --nu n --nv n --center x,y,z
                 --size x,y,z --inner-radius r --quads --mixed --inside id --outside id --merge other.vtu]
  transmission  --mesh m.vtu --domain id=0,alpha=1,k=0,k_im=0 (repeat) --uniform gx,gy,gz |
                --point-source x,y,z [--source-domain 0] --out u.vtu
  eddy2d        --mesh m.vtu --frequency f --conductor domain=1,sigma=5.8e7,mu_r=1,current=1[,voltage=..]
                [--uniform-B bx,by] [--line-current x,y,I] [--grid g.vtu --grid-box x0,y0,x1,y1 --grid-n 80]
  eddy3d        --mesh m.vtu --frequency f --conductor domain=1,sigma=5.8e7,mu_r=1[,impedance=1] (repeat)
                (impedance=1: surface impedance condition, for skin depth << size)
                [--uniform-H hx,hy,hz] [--coil cx,cy,cz,ax,ay,az,radius,current] (repeat)
                [--formulation hpsi|ephi]  (the driver: drivers/eddy3d_hpsi or drivers/eddy3d_ephi)
                + evaluation options below; the result file stores the solution for `evaluate`
  evaluate      --result r.vtu (written by eddy3d) + evaluation options:
                --probe x,y,z (repeat): H, B and A (air) or E, J (conductor) at the point
                --receiver cx,cy,cz,ax,ay,az,radius[,corners] (repeat): flux and EMF of a coil
                --field-grid g.vtu --grid-origin x,y,z --grid-u ux,uy,uz --grid-v vx,vy,vz --grid-n 60
  time-series   --in result.vtu [--out prefix] [--steps 24] [--periods 1] [--frequency f]
                every complex field u -> Re(u exp(i omega t)) at the time steps: prefix_NNNN.vtu
                plus prefix.pvd, or one Exodus II file if the name ends in .exo (open either in
                mesh_viewer or ParaView to animate)

common options:
  --out file.vtu  --format binary|ascii|appended  --compress (zlib)
  --hmatrix (ACA + GMRES instead of dense LU)  --aca-eps 1e-6  --eta 2  --tol 1e-8
  --preconditioner ilu|lu|none (near-field preconditioner for GMRES)
  --threads n  --profile (timings and memory, also in the JSON)  --verbose
  --dom-minus-field / --dom-plus-field / --region-field  names of the cell data with the domain ids
)";
}

} // namespace mesh_tools::bem::app

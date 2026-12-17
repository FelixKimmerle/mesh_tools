// Surface meshes: generators, operations, oriented topology and cohomology
// (core/generators/surface_generators, core/surface/*), checked against known geometry and
// topology.
#include "tests.hpp"

#include "core/generators/surface_generators.hpp"
#include "core/field_values.hpp"
#include "core/harmonic.hpp"
#include "core/surface/bodies.hpp"
#include "core/surface/cohomology.hpp"
#include "core/surface/surface_mesh.hpp"
#include "core/surface/surface_topology.hpp"

#include <cmath>
#include <complex>
#include <format>
#include <iostream>
#include <map>
#include <numbers>
#include <string>

using namespace mesh_tools;
using namespace mesh_tools::proc;

namespace
{

int g_failures = 0;
constexpr double pi = std::numbers::pi;

void check(bool condition, const std::string& what)
{
    if (!condition)
    {
        ++g_failures;
        std::cerr << "  [FAIL] " << what << "\n";
    }
}

bool near(double a, double b, double rel)
{
    return std::abs(a - b) <= rel * (1.0 + std::abs(b));
}

void test_generators()
{
    std::cout << "surface generators\n";
    // closed surfaces: Euler characteristic, genus, orientation, volume
    struct Case
    {
        const char* name;
        Mesh64 mesh;
        int genus;
        double volume, rel;
    };
    const Case cases[] = {
        {"icosphere", gen::icosphere(2.0, 4), 0, 4.0 / 3 * pi * 8, 0.03},
        {"cubesphere", gen::cubesphere(1.0, 8), 0, 4.0 / 3 * pi, 0.03},
        {"cubesphere mixed", gen::cubesphere(1.0, 8, true), 0, 4.0 / 3 * pi, 0.03},
        {"box quads", gen::box({0, 0, 0}, {1, 2, 3}, 2, 3, 4), 0, 6.0, 1e-12},
        {"box triangles", gen::box({0, 0, 0}, {1, 2, 3}, 2, 3, 4, true), 0, 6.0, 1e-12},
        {"torus triangles", gen::torus(2.0, 0.5, 48, 24), 1, 2 * pi * pi * 2.0 * 0.25, 0.02},
        {"torus quads", gen::torus(2.0, 0.5, 48, 24, false), 1, 2 * pi * pi * 2.0 * 0.25, 0.02},
        {"uv sphere", gen::uv_sphere(64, 32, 2.0), 0, 4.0 / 3 * pi * 8, 0.01},
    };
    for (const auto& c : cases)
    {
        const SurfaceTopology t = build_surface_topology(c.mesh);
        const auto info = component_info(t);
        check(t.consistently_oriented, std::format("{}: consistently oriented", c.name));
        check(info.size() == 1 && info[0].closed, std::format("{}: one closed component", c.name));
        check(!info.empty() && info[0].genus == c.genus && info[0].euler == 2 - 2 * c.genus,
              std::format("{}: genus {}", c.name, c.genus));
        check(near(enclosed_volume(c.mesh, 1), c.volume, c.rel),
              std::format("{}: volume {} vs {}", c.name, enclosed_volume(c.mesh, 1), c.volume));
        check(near(enclosed_volume(c.mesh, 0), -enclosed_volume(c.mesh, 1), 1e-12),
              std::format("{}: the outside sees the negative volume", c.name));
    }
    check(near(total_measure(gen::box({0, 0, 0}, {1, 2, 3}, 2, 3, 4)), 22.0, 1e-12), "box: surface area 22");
    check(num_cells(gen::icosphere(1.0, 2).cell_blocks[0]) == 320, "icosphere level 2: 320 triangles");

    // curves
    const Mesh64 c = gen::circle(1.0, 256);
    check(surface_dim(c) == 2, "circle: a curve");
    check(near(enclosed_volume(c, 1), pi, 1e-3), "circle: area pi");
    check(near(total_measure(c), 2 * pi, 1e-4), "circle: length 2 pi");
    const Mesh64 a = gen::annulus(1.0, 0.5, 256, 128);
    check(near(enclosed_volume(a, 1), pi * 0.75, 1e-3), "annulus: area of the ring");
    check(near(enclosed_volume(a, 2), pi * 0.25, 1e-3), "annulus: area of the hole");
    check(near(enclosed_volume(gen::rectangle({0, 0, 0}, {2, 1, 0}, 4, 2), 1), 2.0, 1e-12), "rectangle: area 2");
    const auto at = build_surface_topology(a);
    check(at.num_components == 2 && at.consistently_oriented && at.boundary_edges.empty(),
          "annulus: two closed, oriented curves");
}

void test_operations()
{
    std::cout << "surface operations\n";
    for (bool tri : {true, false})
    {
        const Mesh64 m = gen::torus(2.0, 0.5, 12, 6, tri);
        const Mesh64 r = refine_uniform(m);
        check(near(total_measure(r), total_measure(m), 1e-12) || !tri,
              "refine_uniform keeps the area of flat triangles");
        const auto rt = build_surface_topology(r);
        check(rt.consistently_oriented && component_info(rt)[0].genus == 1, "refined torus: still genus 1");
        const Mesh64 f = flip_orientation(m);
        check(near(enclosed_volume(f, 1), enclosed_volume(m, 1), 1e-12),
              "flip_orientation reverses the cells and swaps the domains: same regions");
        const auto [dm, dp] = cell_domains(f, {0, 0});
        check(dm == 0 && dp == 1, "flip_orientation: dom_minus / dom_plus swapped");
        const Mesh64 two = merge(m, transformed(m, 1.0, {10, 0, 0}));
        const auto tt = build_surface_topology(two);
        check(tt.num_components == 2 && num_points(two) == 2 * num_points(m), "merge: disjoint union");
        check(near(enclosed_volume(two, 1), 2 * enclosed_volume(m, 1), 1e-12), "merge: volumes add up");
        check(near(enclosed_volume(transformed(m, 2.0, {1, 2, 3}), 1), 8 * enclosed_volume(m, 1), 1e-12),
              "transformed: volume scales with the cube");
    }
    // point loops: unit square in the xy-plane, counter-clockwise
    const Eigen::Vector3d sq[4] = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}};
    check(near(loop_measure(sq), 1.0, 1e-14) && (loop_normal(sq) - Eigen::Vector3d(0, 0, 1)).norm() < 1e-14 &&
              near(loop_diameter(sq), std::sqrt(2.0), 1e-14),
          "unit square: area 1, normal +z, diameter sqrt 2");
}

void test_incidence()
{
    std::cout << "surface incidences\n";
    // curl grad = 0: cell_edge_incidence * edge_node_incidence = 0
    for (bool tri : {true, false})
    {
        const SurfaceTopology t = build_surface_topology(gen::torus(2.0, 0.5, 8, 6, tri));
        const Incidence d0 = edge_node_incidence(t), d1 = cell_edge_incidence(t);
        std::map<std::pair<int64_t, int64_t>, double> D0;
        for (size_t k = 0; k < d0.val.size(); ++k)
        {
            D0[{d0.row[k], d0.col[k]}] += d0.val[k];
        }
        std::map<std::pair<int64_t, int64_t>, double> prod;
        for (size_t k = 0; k < d1.val.size(); ++k)
        {
            for (int64_t n = 0; n < d0.cols; ++n)
            {
                auto it = D0.find({d1.col[k], n});
                if (it != D0.end())
                {
                    prod[{d1.row[k], n}] += d1.val[k] * it->second;
                }
            }
        }
        double worst = 0;
        for (const auto& [key, v] : prod)
        {
            worst = std::max(worst, std::abs(v));
        }
        check(worst == 0.0, std::format("torus ({}): D1 D0 = 0", tri ? "triangles" : "quads"));
        check(d1.rows == int64_t(t.num_cells()) && d0.rows == int64_t(t.edges.size()), "incidence sizes");
    }
}

void test_cohomology()
{
    std::cout << "surface cohomology\n";
    // two tori (genus 2 in total) and a sphere
    const Mesh64 m = merge(merge(gen::torus(2.0, 0.5, 24, 12), gen::torus(1.0, 0.3, 24, 12, false, {8, 0, 0})),
                           gen::icosphere(0.5, 2, {0, 8, 0}));
    const SurfaceTopology t = build_surface_topology(m);
    const SurfaceCohomology s = surface_cohomology(t);
    const LoopClassification l = classify_loops(m, t, s);
    check(s.genus == 2 && s.generators.size() == 4, "two tori: genus 2, 4 generators");
    const size_t ne = t.edges.size();
    for (size_t i = 0; i < s.dual.size(); ++i)
    {
        for (size_t j = 0; j < s.generators.size(); ++j)
        {
            check(near(period(s.dual[i], loop_chain(s.generators[j], ne)), i == j ? 1.0 : 0.0, 1e-10),
                  "dual cochains: z_i(gamma_j) = delta_ij");
        }
    }
    for (int a = 0; a < s.genus; ++a)
    {
        for (int b = 0; b < s.genus; ++b)
        {
            check(near(period(l.current_fields[a], l.inside_chains[b]), a == b ? 1.0 : 0.0, 1e-10),
                  "current fields: period 1 on their own inside-bounding loop");
            check(near(period(l.current_fields[a], l.outside_chains[b]), 0.0, 1e-10),
                  "current fields: period 0 on outside-bounding loops");
        }
    }
    double worst = 0;
    for (size_t c = 0; c < t.num_cells(); ++c)
    {
        for (const auto& z : l.current_fields)
        {
            double circ = 0;
            for (int k = 0; k < t.loops[c].num_nodes; ++k)
            {
                circ += t.cell_edge_sign[c][k] * z.value[t.cell_edges[c][k]];
            }
            worst = std::max(worst, std::abs(circ));
        }
    }
    check(worst < 1e-10, "current fields are closed (no circulation around a cell)");

    // a loop around the tube of the first torus links its axis circle once: the
    // inside-bounding (meridian) loops link the core circle, the outside-bounding ones do not
    std::vector<Eigen::Vector3d> hopf_a, hopf_b;
    for (int i = 0; i < 64; ++i)
    {
        const double u = 2 * pi * i / 64;
        hopf_a.emplace_back(std::cos(u), std::sin(u), 0);
        hopf_b.emplace_back(1 + std::cos(u), 0, std::sin(u));
    }
    check(near(std::abs(linking_number(hopf_a, hopf_b)), 1.0, 1e-10), "Hopf link: linking number 1");
    std::vector<Eigen::Vector3d> far = hopf_b;
    for (auto& p : far)
    {
        p.x() += 5;
    }
    check(near(linking_number(hopf_a, far), 0.0, 1e-10), "separate circles: linking number 0");
}

void test_harmonic()
{
    std::cout << "harmonic fields\n";
    using cplx = std::complex<double>;
    Mesh64 m = gen::icosphere(1.0, 1);
    const size_t n = num_points(m);
    std::vector<cplx> u(n);
    for (size_t i = 0; i < n; ++i)
    {
        u[i] = cplx(m.points[3 * i], m.points[3 * i + 1]); // Re = x, Im = y
    }
    m.point_data["u"] = Field{"u", 1, u};
    m.point_data["c"] = Field{"c", 1, std::vector<double>(n, 7.0)};
    const TimeSeries64 s = harmonic_time_series(m, 8, 2, 50.0);
    check(s.num_steps() == 16 && near(s.steps[1].time, 1.0 / 400, 1e-12), "16 steps, t = k / (8 * 50 Hz)");
    // t = T/4: Re(u exp(i pi/2)) = -Im(u) = -y
    const auto& q = std::get<std::vector<double>>(s.steps[2].point_data.at("u").data);
    bool ok = true;
    for (size_t i = 0; i < n; ++i)
    {
        ok = ok && std::abs(q[i] + m.points[3 * i + 1]) < 1e-12;
    }
    check(ok, "a quarter period: -Im(u)");
    check(std::get<std::vector<double>>(s.steps[5].point_data.at("c").data)[0] == 7.0, "real fields are kept");
    check(s.mesh.point_data.empty() && s.mesh.cell_blocks.size() == m.cell_blocks.size(), "the series' mesh: geometry");

    // the vector length over all phases: linear (1, 0) -> [0, 1]; circular (1, i) -> |v| = 1 always;
    // elliptical (2, i) -> [1, 2] (field_range_over_phases would say [0, sqrt(5)])
    {
        const std::vector<cplx> v = {{1, 0}, {0, 0}, {1, 0}, {0, 1}, {2, 0}, {0, 1}};
        const Field lin{"v", 2, std::vector<cplx>{v[0], v[1]}};
        const Field circ{"v", 2, std::vector<cplx>{v[2], v[3]}};
        const Field ell{"v", 2, std::vector<cplx>{v[4], v[5]}};
        const ValueRange rl = magnitude_range_over_phases(lin), rc = magnitude_range_over_phases(circ),
                         re = magnitude_range_over_phases(ell);
        check(near(rl.min, 0.0, 1e-12) && near(rl.max, 1.0, 1e-12), "linear polarization: [0, 1]");
        check(near(rc.min, 1.0, 1e-12) && near(rc.max, 1.0, 1e-12), "circular polarization: always 1");
        check(near(re.min, 1.0, 1e-12) && near(re.max, 2.0, 1e-12), "elliptical: [1, 2]");
    }

    // the harmonics of one period: u_h1 = u, the rest 0 (c: h0 = 7)
    TimeSeries64 one = harmonic_time_series(m, 8, 1, 50.0);
    const Mesh64 h = harmonics_of(one, 4);
    const auto& h1 = std::get<std::vector<cplx>>(h.point_data.at("u_h1").data);
    double err = 0;
    for (size_t i = 0; i < n; ++i)
    {
        err = std::max(err, std::abs(h1[i] - u[i]));
        for (int k : {0, 2, 3, 4})
        {
            err = std::max(err,
                           std::abs(std::get<std::vector<cplx>>(h.point_data.at("u_h" + std::to_string(k)).data)[i]));
        }
    }
    check(err < 1e-12, std::format("harmonics_of: u_h1 = u, others 0 (error {:.2g})", err));
    check(std::abs(std::get<std::vector<cplx>>(h.point_data.at("c_h0").data)[0] - 7.0) < 1e-12, "mean of c");

    // dft / idft round trip of a signal with harmonics 0 ... 3 (N = 6: Nyquist included)
    std::vector<Field> x;
    for (int k = 0; k < 6; ++k)
    {
        const double t = 2 * pi * k / 6;
        x.push_back({"s", 2, std::vector<double>{1 + std::cos(t) - 0.5 * std::sin(2 * t), std::cos(3 * t)}});
    }
    const auto H = dft(x, 3);
    const auto y = idft(H, 6);
    double rt = 0;
    for (int k = 0; k < 6; ++k)
    {
        const auto& a = std::get<std::vector<double>>(x[k].data);
        const auto& b = std::get<std::vector<double>>(y[k].data);
        rt = std::max({rt, std::abs(a[0] - b[0]), std::abs(a[1] - b[1])});
    }
    check(rt < 1e-12, std::format("idft(dft(x)) = x (error {:.2g})", rt));
    const auto& H1 = std::get<std::vector<cplx>>(H[1].data);
    const auto& H2 = std::get<std::vector<cplx>>(H[2].data);
    const auto& H3 = std::get<std::vector<cplx>>(H[3].data);
    check(std::abs(H1[0] - 1.0) < 1e-12 && std::abs(H2[0] - cplx(0, 0.5)) < 1e-12 && std::abs(H3[1] - 1.0) < 1e-12,
          "dft: cos -> 1, -0.5 sin(2t) -> 0.5 i, Nyquist cos(3t) -> 1");
}

void test_solid_bodies()
{
    std::cout << "solid bodies\n";
    // a hollow sphere (cavity oriented out of the solid), a sphere inside its cavity, and a
    // wrongly oriented sphere next to it
    const Mesh64 outer = gen::icosphere(1.0, 2);
    const Mesh64 cavity = flip_orientation(gen::icosphere(0.6, 2));
    const Mesh64 inner = gen::icosphere(0.3, 2);
    const Mesh64 away = flip_orientation(gen::icosphere(0.5, 2, {3, 0, 0}));
    const Mesh64 m = merge(merge(merge(outer, cavity), inner), away);
    const SurfaceTopology t = build_surface_topology(m);
    const SolidBodies b = solid_bodies(m, t);
    check(b.num_bodies == 3, "three bodies (hollow sphere, sphere in its cavity, separate sphere)");
    check(b.body_of_component == std::vector<int>{0, 0, 1, 2}, "the cavity belongs to the hollow sphere");
    check(b.depth_of_component == std::vector<int>{0, 1, 2, 0}, "nesting depths");
    check(b.body_parent == std::vector<int>{-1, 0, -1}, "the inner sphere sits in body 0's cavity");
    check(!b.component_flipped[0] && !b.component_flipped[1] && !b.component_flipped[2] && b.component_flipped[3],
          "only the separate sphere is flipped");
    const double v_outer = std::abs(b.component_volume[0]), v_cavity = std::abs(b.component_volume[1]);
    check(near(b.body_volume[0], v_outer - v_cavity, 1e-12), "body volume: outer minus cavity");
    const Mesh64 o = orient_solids(m, t, b);
    const SolidBodies b2 = solid_bodies(o, build_surface_topology(o));
    bool any = false;
    for (bool f : b2.component_flipped)
    {
        any = any || f;
    }
    check(!any, "orient_solids: all normals out of the solids");
    check(near(enclosed_volume(o, 3), b.body_volume[2], 1e-12), "orient_solids: domains set, positive volume");
    // rotation: a quarter turn about x maps y to z
    const Eigen::Matrix3d R = rotation_matrix({1, 0, 0}, pi / 2);
    check((R * Eigen::Vector3d(0, 1, 0) - Eigen::Vector3d(0, 0, 1)).norm() < 1e-15, "rotation_matrix");
    const Mesh64 r = transformed(gen::torus(1.0, 0.3, 24, 8), R, {0, 0, 1});
    check(near(solid_bodies(r, build_surface_topology(r)).body_volume[0],
               solid_bodies(gen::torus(1.0, 0.3, 24, 8), build_surface_topology(gen::torus(1.0, 0.3, 24, 8)))
                   .body_volume[0],
               1e-12),
          "a rotation keeps the volume and the orientation");
}

} // namespace

namespace mesh_tools::test
{
int run_surface_tests()
{
    g_failures = 0;
    test_generators();
    test_operations();
    test_incidence();
    test_cohomology();
    test_solid_bodies();
    test_harmonic();
    if (g_failures == 0)
    {
        std::cout << "All surface tests passed.\n";
    }
    return g_failures;
}
} // namespace mesh_tools::test

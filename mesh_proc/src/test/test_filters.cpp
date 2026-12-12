#include "tests.hpp"

#include "core/cell_geometry.hpp"
#include "core/field_values.hpp"
#include "core/filters/glyphs.hpp"
#include "core/filters/gradient.hpp"
#include "core/filters/vector_calculus.hpp"
#include "core/generators/surface_generators.hpp"
#include "core/mesh_types.hpp"

#include <cmath>
#include <complex>
#include <format>
#include <iostream>
#include <limits>
#include <numbers>
#include <string>

using namespace mesh_tools;
using namespace mesh_tools::proc;

namespace
{

int g_failures = 0;

void check(bool condition, const std::string& what)
{
    if (!condition)
    {
        ++g_failures;
        std::cerr << "  [FAIL] " << what << "\n";
    }
}

bool near(double a, double b)
{
    return std::abs(a - b) <= 1e-9 * (1.0 + std::abs(b));
}

// f = 2x - 3y + 0.5z + 1: the gradient of a linear function is exact on every linear element.
void test_gradient()
{
    std::cout << "gradient\n";
    using namespace elements;
    for (const ElementType& type : {Triangle, Quad, Tet, Pyramid, Wedge, Hex})
    {
        const std::string name = type.get_friendly_name();
        Mesh64 mesh = generate_primitive_mesh(type);
        std::vector<double> f(num_points(mesh));
        for (size_t p = 0; p < f.size(); ++p)
        {
            f[p] = 2.0 * mesh.points[3 * p] - 3.0 * mesh.points[3 * p + 1] + 0.5 * mesh.points[3 * p + 2] + 1.0;
        }
        mesh.point_data["f"] = Field{"f", 1, DataVariant{f}};
        // 2D elements of the reference set lie in z = 0: only the in-plane gradient exists.
        const double gz = type.dim == 3 ? 0.5 : 0.0;

        add_gradient(mesh, {"f", 0, FieldLocation::Cell, "g_cell"});
        const auto& gc = mesh.get_cell_field<double>(0, "g_cell");
        check(gc.size() == 3 * num_cells(mesh.cell_blocks[0]), name + " cell gradient size");
        check(near(gc[0], 2.0) && near(gc[1], -3.0) && near(gc[2], gz),
              std::format("{} cell gradient ({}, {}, {})", name, gc[0], gc[1], gc[2]));

        const std::string pname = add_gradient(mesh, {"f", 0, FieldLocation::Point, ""});
        check(pname == "grad(f)", name + " default output name");
        const auto& gp = mesh.get_point_field<double>(pname);
        bool all = true;
        for (size_t p = 0; p < num_points(mesh); ++p)
        {
            all &= near(gp[3 * p], 2.0) && near(gp[3 * p + 1], -3.0) && near(gp[3 * p + 2], gz);
        }
        check(all, name + " point gradient");
    }
}

// Point cloud on a 40^3 grid with v = (1, 0, 0), one NaN vector.
Mesh64 make_cloud(size_t n)
{
    Mesh64 mesh;
    std::vector<double> v;
    for (size_t i = 0; i < n; ++i)
    {
        for (size_t j = 0; j < n; ++j)
        {
            for (size_t k = 0; k < n; ++k)
            {
                mesh.points.insert(mesh.points.end(), {double(i), double(j), double(k)});
                v.insert(v.end(), {1.0, 0.0, 0.0});
            }
        }
    }
    v[0] = std::numeric_limits<double>::quiet_NaN();
    mesh.point_data["v"] = Field{"v", 3, DataVariant{v}};
    return mesh;
}

void test_glyphs()
{
    std::cout << "glyphs\n";
    const Mesh64 mesh = make_cloud(40); // 64 000 anchors, one of them NaN
    GlyphOptions o;
    o.field = "v";

    o.thinning = GlyphThinning::None;
    GlyphSet all = sample_glyphs(mesh, Eigen::Vector3d::Zero(), o, {}, 1.0f);
    check(all.size() == 64000 - 1, std::format("all glyphs without the NaN one: {}", all.size()));
    check(all.candidates == 64000 - 1, "candidates");
    check(all.max_magnitude == 1.0f && all.min_magnitude == 1.0f, "magnitude range");
    check(all.spacing == 1.0f, "fallback spacing");

    o.thinning = GlyphThinning::Stride;
    o.stride = 10;
    const GlyphSet strided = sample_glyphs(mesh, Eigen::Vector3d::Zero(), o, {}, 1.0f);
    check(strided.size() == 6400, std::format("every 10th: {}", strided.size()));

    o.thinning = GlyphThinning::Even;
    o.max_glyphs = 1000;
    const GlyphSet even = sample_glyphs(mesh, Eigen::Vector3d::Zero(), o, {}, 1.0f);
    check(even.size() <= 1000 && even.size() >= 500, std::format("even: {} glyphs for max 1000", even.size()));
    check(even.spacing > 2.0f, std::format("even spacing grows: {}", even.spacing));

    // Positions are relative to the origin.
    o.thinning = GlyphThinning::None;
    const GlyphSet shifted = sample_glyphs(mesh, Eigen::Vector3d(1.0, 2.0, 3.0), o, {}, 1.0f);
    check(shifted.positions[0] == all.positions[0] - 1.0f && shifted.positions[2] == all.positions[2] - 3.0f,
          "positions relative to origin");

    // Surface only: just the given nodes.
    o.surface_only = true;
    const std::vector<uint32_t> nodes = {1, 2, 3};
    check(sample_glyphs(mesh, Eigen::Vector3d::Zero(), o, nodes, 1.0f).size() == 3, "surface nodes only");

    // Complex vectors: Re(u exp(i phase)); u = (1, i, 0) turns from x (phase 0) to y (-pi/2).
    Mesh64 one;
    one.points = {0.0, 0.0, 0.0};
    one.point_data["u"] = Field{"u", 3, DataVariant{std::vector<std::complex<double>>{{1, 0}, {0, 1}, {0, 0}}}};
    GlyphOptions c;
    c.field = "u";
    c.thinning = GlyphThinning::None;
    const GlyphSet real = sample_glyphs(one, Eigen::Vector3d::Zero(), c, {}, 1.0f);
    check(real.size() == 1 && std::abs(real.vectors[0] - 1.0f) < 1e-6f && std::abs(real.vectors[1]) < 1e-6f,
          "complex vectors: the real part by default");
    c.phase = -std::numbers::pi / 2.0;
    const GlyphSet imag = sample_glyphs(one, Eigen::Vector3d::Zero(), c, {}, 1.0f);
    check(std::abs(imag.vectors[0]) < 1e-6f && std::abs(imag.vectors[1] - 1.0f) < 1e-6f,
          "phase -pi/2: the imaginary part");
}

void test_vector_calculus_and_normals()
{
    std::cout << "vector calculus & normal glyphs\n";
    // Hex grid on [0,2]^3: F(x,y,z) = (x - y, x + 2y, 3z)
    // => curl(F) = (0, 0, 2), div(F) = 1 + 2 + 3 = 6.
    Mesh64 mesh;
    for (int k = 0; k <= 2; ++k)
        for (int j = 0; j <= 2; ++j)
            for (int i = 0; i <= 2; ++i)
                mesh.points.insert(mesh.points.end(), {double(i), double(j), double(k)});
    auto& hexes = mesh.cell_blocks.emplace_back();
    hexes.name = "hexes";
    hexes.element_type = elements::Hex;
    auto nid = [](int i, int j, int k) -> int64_t { return k * 9 + j * 3 + i; };
    for (int k = 0; k < 2; ++k)
        for (int j = 0; j < 2; ++j)
            for (int i = 0; i < 2; ++i)
                hexes.connectivity.insert(hexes.connectivity.end(),
                                          {nid(i, j, k), nid(i + 1, j, k), nid(i + 1, j + 1, k), nid(i, j + 1, k),
                                           nid(i, j, k + 1), nid(i + 1, j, k + 1), nid(i + 1, j + 1, k + 1),
                                           nid(i, j + 1, k + 1)});

    const size_t np = num_points(mesh);
    std::vector<double> F(3 * np);
    for (size_t p = 0; p < np; ++p)
    {
        const Eigen::Vector3d x = point(mesh, int64_t(p));
        F[3 * p + 0] = x.x() - x.y();
        F[3 * p + 1] = x.x() + 2.0 * x.y();
        F[3 * p + 2] = 3.0 * x.z();
    }
    mesh.point_data["F"] = Field{"F", 3, DataVariant{std::move(F)}};

    const std::string curl_name = add_curl(mesh, {.field = "F", .output = FieldLocation::Point});
    const std::string div_name = add_divergence(mesh, {.field = "F", .output = FieldLocation::Point});
    const auto& curl_f = mesh.point_data.at(curl_name);
    const auto& div_f = mesh.point_data.at(div_name);
    for (size_t p = 0; p < np; ++p)
    {
        check(std::abs(field_value(curl_f, p, 0)) < 1e-10 && std::abs(field_value(curl_f, p, 1)) < 1e-10 &&
                  std::abs(field_value(curl_f, p, 2) - 2.0) < 1e-10,
              "curl(F) == (0, 0, 2)");
        check(std::abs(field_value(div_f, p, 0) - 6.0) < 1e-10, "div(F) == 6");
    }

    const std::string mag_name = add_magnitude(mesh, {.field = curl_name, .location = FieldLocation::Point});
    check(std::abs(field_value(mesh.point_data.at(mag_name), 0, 0) - 2.0) < 1e-10, "|curl(F)| == 2");

    add_point_to_cell(mesh, {.field = div_name});
    add_cell_to_point(mesh, {.field = div_name, .output_name = "div_roundtrip"});
    check(std::abs(field_value(mesh.point_data.at("div_roundtrip"), 0, 0) - 6.0) < 1e-10, "point->cell->point");

    warp_by_vector(mesh, {.field = curl_name, .scale = 0.5});
    check(std::abs(mesh.points[2] - 1.0) < 1e-10, "warp_by_vector shifts z by 0.5 * 2 = 1");

    // Normal glyphs on an octasphere: every normal is unit length and points outward (p . n > 0).
    const Mesh64 sphere = gen::octasphere(1.0, 2);
    NormalGlyphOptions no;
    no.location = FieldLocation::Cell;
    no.thinning = GlyphThinning::None;
    const GlyphSet ng = sample_normal_glyphs(sphere, Eigen::Vector3d::Zero(), no, 0.1f);
    check(ng.size() == 128, "octasphere L2 has 128 face normal glyphs");
    for (size_t i = 0; i < ng.size(); ++i)
    {
        const Eigen::Vector3f p(ng.positions[3 * i], ng.positions[3 * i + 1], ng.positions[3 * i + 2]);
        const Eigen::Vector3f n(ng.vectors[3 * i], ng.vectors[3 * i + 1], ng.vectors[3 * i + 2]);
        check(std::abs(n.norm() - 1.0f) < 1e-5f && p.dot(n) > 0.0f, "unit outward face normal");
    }

    // Quad mesh (cubesphere): quads are stored in prism order (0, 1, 3, 2); verify both face
    // and vertex normals point strictly outward along the radial direction.
    const Mesh64 cs = gen::cubesphere(1.0, 4);
    for (FieldLocation loc : {FieldLocation::Cell, FieldLocation::Point})
    {
        NormalGlyphOptions qopt;
        qopt.location = loc;
        qopt.thinning = GlyphThinning::None;
        const GlyphSet qg = sample_normal_glyphs(cs, Eigen::Vector3d::Zero(), qopt, 0.1f);
        check(qg.size() == (loc == FieldLocation::Cell ? 96u : 98u), "cubesphere normal glyph count");
        for (size_t i = 0; i < qg.size(); ++i)
        {
            const Eigen::Vector3f p(qg.positions[3 * i], qg.positions[3 * i + 1], qg.positions[3 * i + 2]);
            const Eigen::Vector3f n(qg.vectors[3 * i], qg.vectors[3 * i + 1], qg.vectors[3 * i + 2]);
            check(std::abs(n.norm() - 1.0f) < 1e-5f && p.normalized().dot(n) > 0.98f,
                  "cubesphere quad outward radial normal");
        }
    }
}

} // namespace

namespace mesh_tools::test
{
int run_filter_tests()
{
    g_failures = 0;
    test_gradient();
    test_glyphs();
    test_vector_calculus_and_normals();
    if (g_failures == 0)
    {
        std::cout << "All filter tests passed.\n";
    }
    return g_failures;
}
} // namespace mesh_tools::test

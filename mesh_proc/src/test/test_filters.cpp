#include "tests.hpp"

#include "core/filters/glyphs.hpp"
#include "core/filters/gradient.hpp"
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

} // namespace

namespace mesh_tools::test
{
int run_filter_tests()
{
    g_failures = 0;
    test_gradient();
    test_glyphs();
    if (g_failures == 0)
    {
        std::cout << "All filter tests passed.\n";
    }
    return g_failures;
}
} // namespace mesh_tools::test

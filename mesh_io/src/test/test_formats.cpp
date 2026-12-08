#include "tests.hpp"

#include <cmath>
#include <complex>
#include <cstdint>
#include <fstream>
#include <print>
#include <string>
#include <vector>

#include <mesh.hpp>
#include <mesh_io.hpp>
#include <time_series.hpp>

namespace mesh_tools::test
{
namespace
{

int g_fmt_failures = 0;

void check(bool ok, const std::string& what)
{
    std::println("[{}] {}", ok ? "PASS" : "FAIL", what);
    if (!ok)
    {
        ++g_fmt_failures;
    }
}

bool approx(const std::vector<double>& a, const std::vector<double>& b, double tol = 1e-6)
{
    if (a.size() != b.size())
    {
        return false;
    }
    for (size_t i = 0; i < a.size(); ++i)
    {
        if (std::abs(a[i] - b[i]) > tol)
        {
            return false;
        }
    }
    return true;
}

void test_legacy_vtk()
{
    using namespace elements;
    for (bool bin : {false, true})
    {
        for (ElementType el : {Point, Line, Triangle, Quad, Tet, Pyramid, Wedge, Hex})
        {
            DynamicMesh mesh = generate_primitive_mesh(el).to_dynamic();
            const size_t npts = std::get<std::vector<double>>(mesh.points).size() / 3;
            mesh.point_data["u"] = Field{"u", 1, DataVariant{std::vector<double>(npts, 3.25)}};
            mesh.point_data["v"] = Field{"v", 3, DataVariant{std::vector<double>(npts * 3, -1.5)}};
            mesh.cell_blocks[0].cell_data["mat"] = Field{"mat", 1, DataVariant{std::vector<int32_t>{9}}};

            const std::string path =
                test_output_path("vtk_" + std::string(bin ? "bin_" : "asc_") + el.get_friendly_name() + ".vtk");
            io::write(mesh, path, {{"binary", bin}});
            DynamicMesh back = io::read(path);

            const bool ok =
                approx(std::get<std::vector<double>>(back.points), std::get<std::vector<double>>(mesh.points), 1e-12) &&
                back.cell_blocks.size() == 1 && back.cell_blocks[0].element_type == el &&
                std::get<std::vector<int64_t>>(back.cell_blocks[0].connectivity) ==
                    std::get<std::vector<int64_t>>(mesh.cell_blocks[0].connectivity) &&
                approx(std::get<std::vector<double>>(back.point_data.at("u").data), std::vector<double>(npts, 3.25),
                       1e-12) &&
                back.point_data.at("v").num_components == 3 &&
                std::get<std::vector<int32_t>>(back.cell_blocks[0].cell_data.at("mat").data) == std::vector<int32_t>{9};
            check(ok, std::string("legacy vtk ") + (bin ? "bin " : "asc ") + el.get_friendly_name());
        }
    }
}

void test_stl()
{
    DynamicMesh quad = generate_primitive_mesh(elements::Quad).to_dynamic();
    for (bool bin : {false, true})
    {
        const std::string path = test_output_path(std::string("stl_quad_") + (bin ? "bin" : "asc") + ".stl");
        io::write(quad, path, {{"binary", bin}});
        DynamicMesh back = io::read(path);
        const auto& pts = std::get<std::vector<double>>(back.points);
        const bool ok = pts.size() == 12 && // 4 deduplicated vertices!
                        back.cell_blocks.size() == 1 && back.cell_blocks[0].element_type == elements::Triangle &&
                        std::get<std::vector<int64_t>>(back.cell_blocks[0].connectivity).size() == 6 &&
                        back.cell_blocks[0].cell_data.contains("facet_normals");
        check(ok, std::string("stl ") + (bin ? "binary" : "ascii") + " quad->2 tris + vertex dedup");
    }
}

void test_obj()
{
    DynamicMesh quad = generate_primitive_mesh(elements::Quad).to_dynamic();
    const std::string path = test_output_path("obj_quad.obj");
    io::write(quad, path);
    DynamicMesh back = io::read(path);
    const bool ok =
        approx(std::get<std::vector<double>>(back.points), std::get<std::vector<double>>(quad.points), 1e-12) &&
        back.cell_blocks.size() == 1 && back.cell_blocks[0].element_type == elements::Quad &&
        std::get<std::vector<int64_t>>(back.cell_blocks[0].connectivity) ==
            std::get<std::vector<int64_t>>(quad.cell_blocks[0].connectivity);
    check(ok, "obj quad round-trip preserves cyclic/prism order");

    // Test polygon triangulation, inline comments & v/vt/vn syntax in OBJ
    const std::string poly_path = test_output_path("obj_poly.obj");
    std::ofstream(poly_path)
        << "v 0 0 0 # origin\nv 1 0 0\nv 1 1 0\nv 0.5 1.5 0\nv 0 1 0\nf 1/1/1 2/2/1 3/3/1 4/4/1 5/5/1 # pentagon\n";
    DynamicMesh poly = io::read(poly_path);
    check(poly.cell_blocks.size() == 1 && poly.cell_blocks[0].element_type == elements::Triangle &&
              std::get<std::vector<int64_t>>(poly.cell_blocks[0].connectivity).size() == 9,
          "obj pentagon triangulated + inline comments + v/vt/vn parsed");
}

void test_pvd()
{
    DynamicTimeSeries ts;
    ts.mesh = generate_primitive_mesh(elements::Tet).to_dynamic();
    for (int k = 0; k < 3; ++k)
    {
        TimeStep step;
        step.time = 0.5 * k;
        step.point_data["phi"] = Field{"phi", 1, DataVariant{std::vector<double>{0.0 + k, 1.0 + k, 2.0 + k, 3.0 + k}}};
        step.cell_data.resize(1);
        step.cell_data[0]["id"] = Field{"id", 1, DataVariant{std::vector<int32_t>{10 + k}}};
        ts.steps.push_back(std::move(step));
    }

    const std::string path = test_output_path("pvd_series.pvd");
    io::write_time_series(ts, path, {{"format", "binary"}, {"compress", true}});

    DynamicTimeSeries back = io::read_time_series(path, {{"file_format", "pvd"}});
    const bool ok =
        back.num_steps() == 3 && approx(back.times(), {0.0, 0.5, 1.0}, 1e-12) &&
        approx(std::get<std::vector<double>>(back.steps[2].point_data.at("phi").data), {2.0, 3.0, 4.0, 5.0}, 1e-12) &&
        std::get<std::vector<int32_t>>(back.steps[1].cell_data[0].at("id").data) == std::vector<int32_t>{11};
    check(ok, "pvd time-series round-trip (3 steps, explicit file_format='pvd')");

    // Verify get_extension ignores dots in parent directory names
    bool threw_no_ext = false;
    try
    {
        (void)io::get_extension("dir.with.dots/mesh_no_ext");
    }
    catch (const std::runtime_error&)
    {
        threw_no_ext = true;
    }
    check(threw_no_ext, "get_extension ignores dots in parent directory");
    check(io::get_extension("dir.with.dots/mesh.VTU") == "vtu", "get_extension lowercases filename extension");
}

} // namespace

int run_extra_format_tests()
{
    g_fmt_failures = 0;
    test_legacy_vtk();
    test_stl();
    test_obj();
    test_pvd();
    if (g_fmt_failures > 0)
    {
        std::println("{} extra format checks failed", g_fmt_failures);
    }
    else
    {
        std::println("All extra format checks passed");
    }
    return g_fmt_failures;
}

} // namespace mesh_tools::test

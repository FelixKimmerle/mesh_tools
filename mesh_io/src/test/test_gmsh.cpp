#include "tests.hpp"

#include <cmath>
#include <complex>
#include <cstdint>
#include <fstream>
#include <print>
#include <stdexcept>
#include <string>
#include <vector>

#include <mesh.hpp>
#include <mesh_io.hpp>

namespace mesh_tools::test
{
namespace
{

int g_gmsh_failures = 0;

void check(bool ok, const std::string& what)
{
    std::println("[{}] {}", ok ? "PASS" : "FAIL", what);
    if (!ok)
    {
        ++g_gmsh_failures;
    }
}

bool approx(const std::vector<double>& a, const std::vector<double>& b, double tol = 1e-12)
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

void test_gmsh_primitives()
{
    using namespace elements;
    for (const std::string& ver : {"2.2", "4.1"})
    {
        for (bool bin : {false, true})
        {
            for (ElementType el : {Point, Line, Triangle, Quad, Tet, Pyramid, Wedge, Hex})
            {
                DynamicMesh mesh = generate_primitive_mesh(el).to_dynamic();
                const std::string path =
                    test_output_path("gmsh_" + ver + (bin ? "_bin_" : "_asc_") + el.get_friendly_name() + ".msh");
                io::write(mesh, path, {{"version", ver}, {"binary", bin}});
                DynamicMesh back = io::read(path);

                const bool pts_ok =
                    approx(std::get<std::vector<double>>(back.points), std::get<std::vector<double>>(mesh.points));
                const bool blk_ok = back.cell_blocks.size() == 1 && back.cell_blocks[0].element_type == el &&
                                    std::get<std::vector<int64_t>>(back.cell_blocks[0].connectivity) ==
                                        std::get<std::vector<int64_t>>(mesh.cell_blocks[0].connectivity);
                check(pts_ok && blk_ok, "gmsh " + ver + (bin ? " bin " : " asc ") + el.get_friendly_name());
            }
        }
    }
}

void test_gmsh_data_and_physical_names()
{
    DynamicMesh mesh = generate_primitive_mesh(elements::Hex).to_dynamic();
    mesh.field_data["domain"] = Field{"domain", 1, DataVariant{std::vector<int32_t>{42, 3}}};
    mesh.cell_blocks[0].cell_data["gmsh:physical"] = Field{"gmsh:physical", 1, DataVariant{std::vector<int32_t>{42}}};
    mesh.cell_blocks[0].cell_data["mat"] = Field{"mat", 1, DataVariant{std::vector<double>{7.5}}};

    std::vector<double> temp(8);
    std::vector<std::complex<double>> z(8);
    for (size_t i = 0; i < 8; ++i)
    {
        temp[i] = static_cast<double>(i) * 2.5 - 1.0;
        z[i] = {static_cast<double>(i), -static_cast<double>(i) * 0.5};
    }
    mesh.point_data["temp"] = Field{"temp", 1, DataVariant{std::move(temp)}};
    mesh.point_data["z"] = Field{"z", 1, DataVariant{std::move(z)}};

    for (const std::string& ver : {"2.2", "4.1"})
    {
        for (bool bin : {false, true})
        {
            const std::string path = test_output_path("gmsh_data_" + ver + (bin ? "_b" : "_a") + ".msh");
            io::write(mesh, path, {{"version", ver}, {"binary", bin}});
            DynamicMesh back = io::read(path, {{"merge_complex", true}});

            const bool fn_ok =
                back.field_data.contains("domain") &&
                std::get<std::vector<int32_t>>(back.field_data.at("domain").data) == std::vector<int32_t>{42, 3};
            const bool phys_ok =
                back.cell_blocks[0].cell_data.contains("gmsh:physical") &&
                std::get<std::vector<int32_t>>(back.cell_blocks[0].cell_data.at("gmsh:physical").data) ==
                    std::vector<int32_t>{42};
            const bool mat_ok =
                approx(std::get<std::vector<double>>(back.cell_blocks[0].cell_data.at("mat").data), {7.5});
            const bool temp_ok = approx(std::get<std::vector<double>>(back.point_data.at("temp").data),
                                        std::get<std::vector<double>>(mesh.point_data.at("temp").data));
            const bool z_ok = back.point_data.contains("z") &&
                              std::get<std::vector<std::complex<double>>>(back.point_data.at("z").data) ==
                                  std::get<std::vector<std::complex<double>>>(mesh.point_data.at("z").data);
            check(fn_ok && phys_ok && mat_ok && temp_ok && z_ok,
                  "gmsh data + physical names + complex (" + ver + (bin ? " bin)" : " asc)"));
        }
    }
}

void test_gmsh_sparse_tags_and_skip_higher_order()
{
    // Hand-crafted MSH 2.2 with sparse node tags (10, 20, 30, 40) + a quadratic triangle (type 9)
    const std::string msh = R"($MeshFormat
2.2 0 8
$EndMeshFormat
$Nodes
6
10 0 0 0
20 1 0 0
30 0 1 0
40 0.5 0 0
50 0.5 0.5 0
60 0 0.5 0
$EndNodes
$Elements
2
100 9 2 1 1 10 20 30 40 50 60
200 2 2 5 2 10 20 30
$EndElements
)";
    const std::string path = test_output_path("gmsh_sparse_ho.msh");
    std::ofstream(path) << msh;

    bool threw = false;
    try
    {
        (void)io::read(path);
    }
    catch (const std::runtime_error&)
    {
        threw = true;
    }
    check(threw, "gmsh higher-order element throws by default");

    DynamicMesh m = io::read(path, {{"skip_unsupported_cells", true}});
    check(m.cell_blocks.size() == 1 && m.cell_blocks[0].element_type == elements::Triangle &&
              std::get<std::vector<int64_t>>(m.cell_blocks[0].connectivity) == std::vector<int64_t>{0, 1, 2},
          "gmsh sparse tags remapped + higher-order skipped");
}

} // namespace

int run_gmsh_tests()
{
    g_gmsh_failures = 0;
    test_gmsh_primitives();
    test_gmsh_data_and_physical_names();
    test_gmsh_sparse_tags_and_skip_higher_order();
    if (g_gmsh_failures > 0)
    {
        std::println("{} Gmsh checks failed", g_gmsh_failures);
    }
    else
    {
        std::println("All Gmsh checks passed");
    }
    return g_gmsh_failures;
}

} // namespace mesh_tools::test

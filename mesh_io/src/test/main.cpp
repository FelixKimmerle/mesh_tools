#include "element_type.hpp"
#include <cmath>
#include <cstdint>
#include <print>
#include <string>

#include <mesh.hpp>
#include <mesh_io.hpp>
// Including the VTU format registers it automatically via the static block
#include <formats/io_vtu.hpp>

#include "tests.hpp"

namespace
{

// Twice the area of the triangle (a, b, c).
double tri_area2(const double* a, const double* b, const double* c)
{
    const double u[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
    const double v[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
    const double n[3] = {u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
    return 0.5 * std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
}

// Measure of a primitive from generate_primitive_mesh, using the internal
// node order (quad/hex bases in prism order). Guards against the generator
// collapsing back to degenerate geometry.
double element_measure(const std::vector<double>& p, const mesh_tools::ElementType& el)
{
    using namespace mesh_tools::elements;
    if (el == Point)
        return 0.0;
    if (el == Line)
        return std::sqrt(std::pow(p[3] - p[0], 2) + std::pow(p[4] - p[1], 2) + std::pow(p[5] - p[2], 2));
    if (el == Triangle)
        return tri_area2(&p[0], &p[3], &p[6]);
    if (el == Quad) // prism order: (0,0)(1,0)(0,1)(1,1) -> fan from node 0
        return tri_area2(&p[0], &p[3], &p[6]) + tri_area2(&p[0], &p[6], &p[9]);
    if (el == Tet)
    {
        const double u[3] = {p[3] - p[0], p[4] - p[1], p[5] - p[2]};
        const double v[3] = {p[6] - p[0], p[7] - p[1], p[8] - p[2]};
        const double w[3] = {p[9] - p[0], p[10] - p[1], p[11] - p[2]};
        const double det = u[0] * (v[1] * w[2] - v[2] * w[1]) - u[1] * (v[0] * w[2] - v[2] * w[0]) +
                           u[2] * (v[0] * w[1] - v[1] * w[0]);
        return std::abs(det) / 6.0;
    }
    if (el == Pyramid) // unit quad base (nodes 0-3) + apex one unit up
    {
        const double base = tri_area2(&p[0], &p[3], &p[6]) + tri_area2(&p[0], &p[6], &p[9]);
        return base / 3.0;
    }
    if (el == Wedge) // triangle base extruded one unit
        return tri_area2(&p[0], &p[3], &p[6]);
    if (el == Hex) // quad base extruded one unit
        return tri_area2(&p[0], &p[3], &p[6]) + tri_area2(&p[0], &p[6], &p[9]);
    return -1.0;
}

double expected_measure(const mesh_tools::ElementType& el)
{
    using namespace mesh_tools::elements;
    if (el == Point)
        return 0.0;
    if (el == Line)
        return 1.0;
    if (el == Triangle)
        return 0.5;
    if (el == Quad)
        return 1.0;
    if (el == Tet)
        return 1.0 / 6.0;
    if (el == Pyramid)
        return 1.0 / 3.0;
    if (el == Wedge)
        return 0.5;
    return 1.0; // Hex
}

} // namespace

int main()
{
    mesh_tools::io::vtu::register_format();

    // Read dynamic, then explicitly cast topology and geometry to static types
    //auto mesh = mesh_tools::io::read("res/vox8.vtu").cast<int64_t, float>();

    //std::println("Mesh: {}", mesh);

    // Write works seamlessly on the static mesh via automatic to_dynamic() conversion
    //mesh_tools::io::write(mesh, "res/out_static.vtu", {{"format", "ascii"}});

    // mesh_tools::io::write(m, "res/out_app.vtu", {{"format", "appended"}, {"compress", true}});
    // mesh_tools::io::write(static_mesh, "res/out_bin.vtu", {{"format", "binary"}, {"compress", true}});
    // mesh_tools::io::write(mesh, "res/out_ascii.vtu", {{"format", "ascii"}});

    // mesh_tools::io::write(mesh, "res/out_app.vtu", {{"format", "appended"}, {"compress", true}});
    // mesh_tools::io::write(mesh, "res/out_bin.vtu", {{"format", "binary"}, {"compress", true}});
    // mesh_tools::io::write(mesh, "res/out_ascii.vtu", {{"format", "ascii"}});
    mesh_tools::test::run_vtu_tests();

    using namespace mesh_tools;
    using namespace mesh_tools::elements;

    ElementType c = Point;
    size_t counter = 0;
    int failures = 0;
    while (c.dim <= 3)
    {
        std::println("{}", c);
        auto prim_mesh = generate_primitive_mesh(c);
        std::println("{} {}: {}", counter, c, prim_mesh);

        // Regression check: the generated primitive must be the canonical
        // unit shape, not a degenerate one.
        const double got = element_measure(prim_mesh.points, c);
        const double want = expected_measure(c);
        if (std::abs(got - want) > 1e-12)
        {
            std::println(std::cerr, "MEASURE MISMATCH for {}: got {}, expected {}", c, got, want);
            failures++;
        }
        std::string filename = mesh_tools::test::test_output_path("test_" + std::to_string(counter) + ".vtu");
        io::write(prim_mesh, filename, {{"format", "ascii"}, {"use_pixel_voxel", false}});
        auto other = io::read(filename);
        filename = mesh_tools::test::test_output_path("inout_" + std::to_string(counter) + ".vtu");
        io::write(other, filename, {{"format", "ascii"}, {"use_pixel_voxel", false}});
        c = c.next();
        counter++;
    }

    std::println("--- 0D / 1D ---");
    std::println("{}", Point);
    std::println("{}", Line);

    std::println("\n--- 2D Elements ---");
    std::println("{}", Triangle);
    std::println("{}", Quad);

    std::println("\n--- 3D Elements ---");
    std::println("{}", Tet);
    std::println("{}", Pyramid);
    std::println("{}", Wedge);
    std::println("{}", Hex);

    if (failures > 0)
        std::println(std::cerr, "{} primitive measure checks failed", failures);
    else
        std::println("All primitive measure checks passed");

    return failures;
}

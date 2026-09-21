#include "element_type.hpp"
#include <cstdint>
#include <print>
#include <string>

#include <mesh.hpp>
#include <mesh_io.hpp>
// Including the VTU format registers it automatically via the static block
#include <formats/io_vtu.hpp>

int main()
{
    mesh_tools::io::vtu::register_format();

    // Read dynamic, then explicitly cast topology and geometry to static types
    auto mesh = mesh_tools::io::read("res/vox8.vtu").cast<int64_t, float>();

    std::println("Mesh: {}", mesh);

    // Write works seamlessly on the static mesh via automatic to_dynamic() conversion
    mesh_tools::io::write(mesh, "res/out_static.vtu", {{"format", "ascii"}});

    // mesh_tools::io::write(m, "res/out_app.vtu", {{"format", "appended"}, {"compress", true}});
    // mesh_tools::io::write(static_mesh, "res/out_bin.vtu", {{"format", "binary"}, {"compress", true}});
    // mesh_tools::io::write(mesh, "res/out_ascii.vtu", {{"format", "ascii"}});

    // mesh_tools::io::write(mesh, "res/out_app.vtu", {{"format", "appended"}, {"compress", true}});
    // mesh_tools::io::write(mesh, "res/out_bin.vtu", {{"format", "binary"}, {"compress", true}});
    // mesh_tools::io::write(mesh, "res/out_ascii.vtu", {{"format", "ascii"}});

    using namespace mesh_tools;
    using namespace mesh_tools::elements;

    ElementType c;
    size_t counter = 0;
    while (c.dim <= 3)
    {
        std::println("{}", c);
        auto mesh = generate_primitive_mesh(c);
        std::println("{} {}: {}", counter, c, mesh);
        std::string filename = "res/test_" + std::to_string(counter) + ".vtu";
        io::write(mesh, filename, {{"format", "ascii"}, {"use_pixel_voxel", false}});
        auto other = io::read(filename);
        filename = "res/inout_" + std::to_string(counter) + ".vtu";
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

    return 0;
}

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

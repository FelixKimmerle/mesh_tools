#include <base64.h>
#include <cstring>
#include <formats/io_vtu.hpp>
#include <mesh.hpp>
#include <mesh_io.hpp>
#include <print>
#include <pugixml.hpp>
#include <sstream>
#include <string>

int main()
{
    mesh_tools::io::vtu::register_format<int64_t, double>();
    auto mesh = mesh_tools::io::read<int64_t, double>("res/cube_meshio.vtu");
    std::println("Mesh: {}", mesh);
    mesh_tools::io::write(mesh, "res/out.vtu");

    using namespace mesh_tools;
    using namespace mesh_tools::elements;

    std::println("--- 0D / 1D ---");
    std::println("Point:       {}", Point);
    std::println("Line:        {}", Line);

    std::println("\n--- 2D Elements ---");
    std::println("Triangle:    {}", Triangle);
    std::println("Quad:        {}", Quad);

    std::println("\n--- 3D Elements ---");
    std::println("Tetrahedron: {}", Tet);
    std::println("Pyramid:     {}", Pyramid);
    std::println("Wedge:       {}", Wedge);
    std::println("Hexahedron:  {}", Hex);
   

    return 0;
}

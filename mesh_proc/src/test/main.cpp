#include "core/generators/surface_generators.hpp"
#include "core/surface/surface_mesh.hpp"
#include "formats/io_vtu.hpp"
#include "tests.hpp"
#include <filesystem>
#include <iostream>

// Scratch files written by the tests go to <repository>/tmp/mesh_proc_test (ignored by
// git), never into res/.
std::filesystem::path test_output_path(const std::filesystem::path& name)
{
    const auto dir = std::filesystem::path(PROJECT_ROOT_DIR) / "tmp" / "mesh_proc_test";
    std::filesystem::create_directories(dir);
    return dir / name;
}

int main()
{
    std::cout << std::unitbuf; // progress stays visible if a test crashes
    if (mesh_tools::test::run_topology_tests() != 0)
    {
        return 1;
    }
    if (mesh_tools::test::run_filter_tests() != 0)
    {
        return 1;
    }
    if (mesh_tools::test::run_mesh_topology_tests() != 0)
    {
        return 1;
    }
    if (mesh_tools::test::run_surface_tests() != 0)
    {
        return 1;
    }

    // a generated mesh written as VTU, to look at in the viewer
    const auto sphere = mesh_tools::proc::transformed(mesh_tools::proc::gen::uv_sphere(20, 10), 1.0, {10, 0, 0});
    mesh_tools::io::vtu::write_vtu(sphere.to_dynamic(), test_output_path("sphere.vtu").string());

    return 0;
}

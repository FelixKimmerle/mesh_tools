#include "core/geometry.hpp"
#include "formats/io_vtu.hpp"
#include "tests.hpp"
#include <chrono>
#include <Eigen/Geometry>
#include <filesystem>

std::filesystem::path get_resource_path(const std::filesystem::path& subpath)
{
    if (std::filesystem::exists(std::filesystem::path("res") / subpath))
    {
        return std::filesystem::path("res") / subpath;
    }
    return std::filesystem::path(PROJECT_ROOT_DIR) / "res" / subpath;
}

int main()
{
    if (mesh_tools::test::run_topology_tests() != 0)
        return 1;

    int sub = 10;
    std::chrono::high_resolution_clock::time_point start = std::chrono::high_resolution_clock::now();
    //mesh_tools::Mesh<uint64_t, double> sphere = generate_uv_sphere(sub, sub / 2 + 2);
    mesh_tools::Mesh<uint64_t, double> sphere = generate_uv_sphere(sub * 2, sub);
    std::chrono::high_resolution_clock::time_point end = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = end - start;
    std::cout << "Time taken to generate sphere: " << elapsed.count() << "seconds" << std::endl;

    transform(sphere, Eigen::Affine3d(Eigen::Translation3d(10, 0, 0)).matrix());
    mesh_tools::io::vtu::write_vtu(sphere.to_dynamic(), get_resource_path("sphere.vtu").string());
    // scale(sphere);
    // translate(sphere);
    // rotate(sphere);

    return 0;
}

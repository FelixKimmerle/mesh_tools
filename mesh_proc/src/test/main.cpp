#include "core/geometry.hpp"
#include "formats/io_vtu.hpp"
#include <chrono>
#include <eigen3/Eigen/Geometry>

int main()
{
    int sub = 20;
    std::chrono::high_resolution_clock::time_point start = std::chrono::high_resolution_clock::now();
    mesh_tools::Mesh<uint64_t, double> sphere = generate_uv_sphere(sub, sub / 2 + 2);
    std::chrono::high_resolution_clock::time_point end = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = end - start;
    std::cout << "Time taken to generate sphere: " << elapsed.count() << "seconds" << std::endl;

    transform(sphere, Eigen::Affine3d(Eigen::Translation3d(10, 0, 0)).matrix());
    mesh_tools::io::vtu::write_vtu(sphere.to_dynamic(), "../res/sphere.vtu");
    // scale(sphere);
    // translate(sphere);
    // rotate(sphere);

    return 0;
}

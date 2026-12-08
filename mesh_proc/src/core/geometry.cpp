#include "geometry.hpp"
#include <Eigen/Dense>
#include <cmath>
#include <cstdint>

template <typename T> int sgn(T val)
{
    return (T(0) < val) - (val < T(0));
}

mesh_tools::Mesh<uint64_t, double> generate_uv_sphere(uint64_t long_subdiv, uint64_t lat_subdiv)
{
    mesh_tools::Mesh<uint64_t, double> result;
    result.points.reserve(((lat_subdiv - 1) * long_subdiv + 2) * 3); // +2 for the poles

    for (uint64_t i = 1; i < lat_subdiv; i++)
    {
        double theta = i * M_PI / lat_subdiv;

        for (uint64_t j = 0; j < long_subdiv; j++)
        {
            double phi = j * 2.0 * M_PI / long_subdiv;

            double x = std::sin(theta) * std::cos(phi);
            double y = std::sin(theta) * std::sin(phi);
            double z = std::cos(theta);
            result.points.insert(result.points.end(), {x, y, z});
        }
    }

    // add the north pole
    size_t north_pole_index = result.points.size() / 3;
    result.points.insert(result.points.end(), {0.0, 0.0, 1.0});

    // add the south pole
    size_t south_pole_index = result.points.size() / 3;
    result.points.insert(result.points.end(), {0.0, 0.0, -1.0});

    mesh_tools::Mesh<uint64_t, double>::CellBlock cellblock;
    cellblock.element_type = mesh_tools::ElementType(0, 2, 1);
    // cellblock.connectivity.resize(long_subdiv * (lat_subdiv - 1) * 3 + 2 * long_subdiv);
    cellblock.connectivity.reserve((long_subdiv * (lat_subdiv - 1) * 2 + 2 * long_subdiv) * 3);

    // create the connectivity for the sphere
    for (uint64_t i = 0; i < lat_subdiv - 2; i++)
    {
        for (uint64_t j = 0; j < long_subdiv; j++)
        {
            uint64_t p1 = i * long_subdiv + j;
            uint64_t p2 = i * long_subdiv + (j + 1) % long_subdiv;
            uint64_t p3 = (i + 1) * long_subdiv + j;
            uint64_t p4 = (i + 1) * long_subdiv + (j + 1) % long_subdiv;

            cellblock.connectivity.insert(cellblock.connectivity.end(), {p1, p3, p2});
            cellblock.connectivity.insert(cellblock.connectivity.end(), {p2, p3, p4});
        }
    }

    for (uint64_t j = 0; j < long_subdiv; j++)
    {
        {
            uint64_t p1 = j;
            uint64_t p2 = (j + 1) % long_subdiv;
            cellblock.connectivity.insert(cellblock.connectivity.end(), {p1, p2, north_pole_index});
        }
        {
            uint64_t p1 = (lat_subdiv - 2) * long_subdiv + j;
            uint64_t p2 = (lat_subdiv - 2) * long_subdiv + (j + 1) % long_subdiv;
            cellblock.connectivity.insert(cellblock.connectivity.end(), {p1, south_pole_index, p2});
        }
    }

    result.cell_blocks.push_back(std::move(cellblock));
    return result;
}

void transform(mesh_tools::Mesh<uint64_t, double>& mesh, const Eigen::Matrix4d& transformation)
{
    if (mesh.points.empty())
    {
        return;
    }

    // Map the entire std::vector<double> as a 3 x N matrix in-place
    auto pts = Eigen::Map<Eigen::Matrix3Xd>(mesh.points.data(), 3, mesh.points.size() / 3);

    // Apply 3x3 rotation/scale + 3x1 translation across all columns simultaneously
    pts = (transformation.topLeftCorner<3, 3>() * pts).colwise() + transformation.topRightCorner<3, 1>();
}

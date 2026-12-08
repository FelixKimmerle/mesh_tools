#pragma once

#include "mesh.hpp"
#include <Eigen/Dense>
#include <cstdint>

mesh_tools::Mesh<uint64_t, double> generate_uv_sphere(uint64_t long_subdiv, uint64_t lat_subdiv);

void transform(mesh_tools::Mesh<uint64_t, double>& mesh, const Eigen::Matrix4d& transformation);

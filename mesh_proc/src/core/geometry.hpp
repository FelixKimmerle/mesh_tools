#pragma once

#include "mesh.hpp"
#include <cstdint>

mesh_tools::Mesh<uint64_t, double> generate_uv_sphere(uint64_t long_subdiv, uint64_t lat_subdiv);

void scale(mesh_tools::Mesh<uint64_t, double> &mesh);
void translate(mesh_tools::Mesh<uint64_t, double> &mesh);
void rotate(mesh_tools::Mesh<uint64_t, double> &mesh);
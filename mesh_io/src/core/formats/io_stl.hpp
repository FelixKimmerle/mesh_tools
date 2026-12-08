#pragma once

#include <mesh.hpp>
#include <mesh_io.hpp>

#include <string>

namespace mesh_tools::io::stl
{

// Registers .stl format (ASCII and binary).
void register_format();

DynamicMesh read_stl(const std::string& filepath, const IOArgs& args = {});
void write_stl(const DynamicMesh& mesh, const std::string& filepath, const IOArgs& args = {});

} // namespace mesh_tools::io::stl

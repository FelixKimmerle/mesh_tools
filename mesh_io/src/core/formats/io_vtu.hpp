#pragma once

#include <mesh.hpp>
#include <mesh_io.hpp>
#include <string>

namespace mesh_tools::io::vtu {

// Explicitly guarantees the VTU format is linked and registered
void register_format();

DynamicMesh read_vtu(const std::string& filepath, const IOArgs& args = {});
void write_vtu(const DynamicMesh& mesh, const std::string& filepath, const IOArgs& args = {});

} // namespace mesh_tools::io::vtu
#pragma once

#include <mesh.hpp>
#include <mesh_io.hpp>

#include <string>

namespace mesh_tools::io::obj
{

// Registers Wavefront .obj format.
void register_format();

DynamicMesh read_obj(const std::string& filepath, const IOArgs& args = {});
void write_obj(const DynamicMesh& mesh, const std::string& filepath, const IOArgs& args = {});

} // namespace mesh_tools::io::obj

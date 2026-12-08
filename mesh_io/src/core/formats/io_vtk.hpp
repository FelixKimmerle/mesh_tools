#pragma once

#include <mesh.hpp>
#include <mesh_io.hpp>

#include <string>

namespace mesh_tools::io::vtk_legacy
{

// Registers legacy .vtk format (UNSTRUCTURED_GRID and POLYDATA, ASCII & binary).
void register_format();

DynamicMesh read_vtk(const std::string& filepath, const IOArgs& args = {});
void write_vtk(const DynamicMesh& mesh, const std::string& filepath, const IOArgs& args = {});

} // namespace mesh_tools::io::vtk_legacy

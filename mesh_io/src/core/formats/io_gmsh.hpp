#pragma once

#include <mesh.hpp>
#include <mesh_io.hpp>

#include <string>

namespace mesh_tools::io::gmsh
{

// Registers Gmsh extensions/formats (.msh, gmsh, gmsh22, gmsh4, gmsh41).
void register_format();

// Reads Gmsh MSH 2.2 or 4.1 (ASCII or binary, auto-detected from $MeshFormat).
// Supported args:
//   - "skip_unsupported_cells" (bool, default false)
//   - "merge_complex" (bool, default false)
DynamicMesh read_gmsh(const std::string& filepath, const IOArgs& args = {});

// Writes Gmsh MSH 4.1 (default) or 2.2 (version="2.2" or file_format="gmsh22").
// Supported args:
//   - "binary" (bool, default true) or "format" ("binary" | "ascii")
//   - "version" ("4.1" | "2.2", default "4.1")
void write_gmsh(const DynamicMesh& mesh, const std::string& filepath, const IOArgs& args = {});

} // namespace mesh_tools::io::gmsh

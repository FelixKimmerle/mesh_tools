#pragma once

#include "core/mesh_types.hpp"

#include <filesystem>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

// Registers all mesh_io formats (idempotent, thread-safe).
void register_mesh_formats();

// File extensions (without dot, lower case) mesh_io can read.
std::vector<std::string> readable_extensions();

// Reads a mesh file with mesh_io and converts it to the mesh_proc working type.
// Cells mesh_io cannot represent are skipped (mesh_io logs a warning).
// Throws std::runtime_error with a readable message on failure.
proc::Mesh64 load_mesh_file(const std::filesystem::path& path);

} // namespace mesh_tools::viewer

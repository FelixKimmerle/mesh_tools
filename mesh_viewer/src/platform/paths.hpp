#pragma once

#include <filesystem>

namespace mesh_tools::viewer
{

// Directory containing the executable (compiled shaders are copied there by CMake).
std::filesystem::path executable_dir();

// Where shaders ("<dir>/shaders/*.spv") and resources ("<dir>/res/...") are when not next to
// the executable: the directory of the Python package.
void set_data_dir(const std::filesystem::path& dir);

// Path of a compiled shader, e.g. shader_path("surface.vert.spv").
std::filesystem::path shader_path(const std::filesystem::path& name);

// Resource lookup: "./res/<subpath>" if it exists, otherwise "<repo>/res/<subpath>".
std::filesystem::path resource_path(const std::filesystem::path& subpath);

} // namespace mesh_tools::viewer

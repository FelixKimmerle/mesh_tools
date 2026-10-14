#pragma once

#include <filesystem>

namespace mesh_tools::viewer
{

// Directory containing the executable (compiled shaders are copied there by CMake).
std::filesystem::path executable_dir();

// Path of a compiled shader, e.g. shader_path("surface.vert.spv").
std::filesystem::path shader_path(const std::filesystem::path& name);

// Resource lookup: "./res/<subpath>" if it exists, otherwise "<repo>/res/<subpath>".
std::filesystem::path resource_path(const std::filesystem::path& subpath);

} // namespace mesh_tools::viewer

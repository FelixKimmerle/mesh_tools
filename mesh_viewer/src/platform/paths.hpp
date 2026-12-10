#pragma once

#include <filesystem>

namespace mesh_tools::viewer
{

// Directory containing the executable (the build copies the compiled shaders there).
std::filesystem::path executable_dir();

// Where shaders ("<dir>/shaders/*.spv") and resources ("<dir>/res/...") are when not next to
// the executable: the directory of the Python package.
void set_data_dir(const std::filesystem::path& dir);

// Path of a compiled shader, e.g. shader_path("surface.vert.spv").
std::filesystem::path shader_path(const std::filesystem::path& name);

// Resource lookup: the Python package's "res/", else "res/<subpath>" next to the executable or in
// the working directory, else "<repo>/res/<subpath>".
std::filesystem::path resource_path(const std::filesystem::path& subpath);

// Log files: next to the executable (a build or an unpacked release), or the per-user data
// directory when installed as the Python package (site-packages is no place for them).
std::filesystem::path log_dir();
// F12 screenshots: "screenshots/" next to the executable, or the working directory when installed.
std::filesystem::path screenshot_dir();

} // namespace mesh_tools::viewer

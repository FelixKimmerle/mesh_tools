#pragma once

#include <filesystem>
#include <string>
#include <string_view>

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

// Log files: next to the executable (a build or an unpacked release), else (installed as the
// Python package, or a read-only folder such as /opt) the per-user data directory.
std::filesystem::path log_dir();
// The layout file (window layout and application settings, AppSettings::save_layout): in the
// per-user data directory, e.g. ~/.local/share/mesh_viewer/mesh_viewer.ini, %APPDATA%\mesh_viewer\.
std::filesystem::path layout_file();
// The settings of the parallax view (camera, displays, calibration), in the same directory.
std::filesystem::path parallax_file();
// The settings of the VR headset, in the same directory.
std::filesystem::path headset_file();
std::filesystem::path stereo_file();
// F12 screenshots: "screenshots/" next to the executable, else the working directory.
std::filesystem::path screenshot_dir();
// The user's own folder, e.g. /home/<name>.
std::filesystem::path home_dir();

// Paths as the user interface and settings files have them.
std::string to_utf8(const std::filesystem::path& path);
std::filesystem::path from_utf8(std::string_view text);

} // namespace mesh_tools::viewer

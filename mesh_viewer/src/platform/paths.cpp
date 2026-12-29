#include "paths.hpp"

#include <SDL3/SDL_filesystem.h>
#include <cstdio>
#include <SDL3/SDL_stdinc.h>

namespace mesh_tools::viewer
{

namespace
{
std::filesystem::path g_data_dir; // set_data_dir(): the Python package
} // namespace

void set_data_dir(const std::filesystem::path& dir)
{
    g_data_dir = dir;
}

std::filesystem::path executable_dir()
{
    // SDL caches the result; the returned string must not be freed.
    const char* base = SDL_GetBasePath();
    return base ? std::filesystem::path(base) : std::filesystem::current_path();
}

std::filesystem::path shader_path(const std::filesystem::path& name)
{
    if (!g_data_dir.empty())
    {
        return g_data_dir / "shaders" / name;
    }
    const auto next_to_exe = executable_dir() / name;
    if (std::filesystem::exists(next_to_exe))
    {
        return next_to_exe;
    }
    return name; // fall back to the working directory (old behaviour)
}

std::filesystem::path resource_path(const std::filesystem::path& subpath)
{
    if (!g_data_dir.empty())
    {
        return g_data_dir / "res" / subpath;
    }
    for (const auto& dir : {executable_dir(), std::filesystem::path()})
    {
        if (const auto p = dir / "res" / subpath; std::filesystem::exists(p))
        {
            return p;
        }
    }
    return std::filesystem::path(PROJECT_ROOT_DIR) / "res" / subpath;
}

namespace
{
// Whether files can be created in `dir` (created if missing): not for a read-only install
// (/opt, Program Files).
bool writable_dir(const std::filesystem::path& dir)
{
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    if (ec)
    {
        return false;
    }
    const std::filesystem::path probe = dir / ".mesh_viewer_write_test";
    std::FILE* f = std::fopen(probe.string().c_str(), "w");
    if (!f)
    {
        return false;
    }
    std::fclose(f);
    std::filesystem::remove(probe, ec);
    return true;
}

std::filesystem::path user_data_dir()
{
    // e.g. ~/.local/share/mesh_viewer/ (Linux), %APPDATA%/mesh_viewer (Windows)
    char* pref = SDL_GetPrefPath(nullptr, "mesh_viewer");
    std::filesystem::path dir = pref ? std::filesystem::path(pref) : std::filesystem::temp_directory_path() / "mesh_viewer";
    SDL_free(pref);
    return dir;
}
} // namespace

std::filesystem::path log_dir()
{
    // a build or an unpacked release: next to the executable, if it may write there
    if (g_data_dir.empty() && writable_dir(executable_dir() / "logs"))
    {
        return executable_dir() / "logs";
    }
    return user_data_dir() / "logs"; // installed (pip) or a read-only folder
}

std::filesystem::path layout_file()
{
    return user_data_dir() / "mesh_viewer.ini";
}

std::filesystem::path parallax_file()
{
    return user_data_dir() / "parallax.ini";
}

std::filesystem::path headset_file()
{
    return user_data_dir() / "headset.ini";
}

std::filesystem::path stereo_file()
{
    return user_data_dir() / "stereo.ini";
}

std::filesystem::path screenshot_dir()
{
    if (g_data_dir.empty() && writable_dir(executable_dir() / "screenshots"))
    {
        return executable_dir() / "screenshots";
    }
    return std::filesystem::current_path(); // where the user started it, like other command line tools
}

std::filesystem::path home_dir()
{
    const char* home = SDL_GetUserFolder(SDL_FOLDER_HOME);
    std::error_code ec;
    return home ? from_utf8(home) : std::filesystem::current_path(ec);
}

std::string to_utf8(const std::filesystem::path& path)
{
    const std::u8string text = path.u8string();
    return {text.begin(), text.end()};
}

std::filesystem::path from_utf8(std::string_view text)
{
    return std::u8string(text.begin(), text.end());
}

} // namespace mesh_tools::viewer

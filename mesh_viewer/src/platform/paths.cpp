#include "paths.hpp"

#include <SDL3/SDL_filesystem.h>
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

std::filesystem::path log_dir()
{
    if (g_data_dir.empty())
    {
        return executable_dir() / "logs";
    }
    // Installed (pip): the per-user data directory, e.g. ~/.local/share/mesh_viewer/.
    char* pref = SDL_GetPrefPath(nullptr, "mesh_viewer");
    std::filesystem::path dir = pref ? std::filesystem::path(pref) : std::filesystem::temp_directory_path() / "mesh_viewer";
    SDL_free(pref);
    return dir / "logs";
}

std::filesystem::path screenshot_dir()
{
    // Installed (pip): where the user started it, like other command line tools.
    return g_data_dir.empty() ? executable_dir() / "screenshots" : std::filesystem::current_path();
}

} // namespace mesh_tools::viewer

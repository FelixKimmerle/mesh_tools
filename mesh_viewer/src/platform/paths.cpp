#include "paths.hpp"

#include <SDL3/SDL_filesystem.h>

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
    const auto local = std::filesystem::path("res") / subpath;
    if (std::filesystem::exists(local))
    {
        return local;
    }
    return std::filesystem::path(PROJECT_ROOT_DIR) / "res" / subpath;
}

} // namespace mesh_tools::viewer

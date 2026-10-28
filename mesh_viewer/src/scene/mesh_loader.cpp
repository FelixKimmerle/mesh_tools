#include "mesh_loader.hpp"

#include "formats/io_vtu.hpp"
#include "mesh_io.hpp"

#include <algorithm>
#include <cctype>
#include <mutex>
#include <stdexcept>

namespace mesh_tools::viewer
{

void register_mesh_formats()
{
    static std::once_flag once;
    std::call_once(once, [] { io::vtu::register_format(); });
}

std::vector<std::string> readable_extensions()
{
    register_mesh_formats();
    std::vector<std::string> result;
    for (const auto& [ext, reader] : io::FormatRegistry::readers())
        result.push_back(ext);
    std::sort(result.begin(), result.end());
    return result;
}

proc::Mesh64 load_mesh_file(const std::filesystem::path& path)
{
    register_mesh_formats();
    if (!std::filesystem::exists(path))
        throw std::runtime_error("File not found: " + path.string());

    std::string ext = path.extension().string();
    if (!ext.empty())
        ext.erase(0, 1);
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return char(std::tolower(c)); });
    if (!io::FormatRegistry::readers().contains(ext))
        throw std::runtime_error("Unsupported file format '." + ext + "': " + path.string());

    DynamicMesh mesh = io::read(path.string(), {{"skip_unsupported_cells", true}});
    return mesh.cast<int64_t, double>();
}

} // namespace mesh_tools::viewer

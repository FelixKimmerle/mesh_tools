#include "mesh_loader.hpp"

#include "mesh_io.hpp"

#include <algorithm>
#include <cctype>
#include <stdexcept>
#include <unordered_set>

namespace mesh_tools::viewer
{

void register_mesh_formats()
{
    io::register_builtin_formats();
}

std::vector<std::string> readable_extensions()
{
    register_mesh_formats();
    std::unordered_set<std::string> unique;
    for (const auto& [ext, reader] : io::FormatRegistry::readers())
    {
        unique.insert(ext);
    }
    for (const auto& [ext, reader] : io::TimeSeriesRegistry::readers())
    {
        unique.insert(ext);
    }
    std::vector<std::string> result(unique.begin(), unique.end());
    std::sort(result.begin(), result.end());
    return result;
}

LoadedMesh load_mesh_or_series(const std::filesystem::path& path)
{
    register_mesh_formats();
    if (!std::filesystem::exists(path))
    {
        throw std::runtime_error("File not found: " + path.string());
    }

    std::string ext = path.extension().string();
    if (!ext.empty())
    {
        ext.erase(0, 1);
    }
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return char(std::tolower(c)); });

    const io::IOArgs args = {{"skip_unsupported_cells", true}};

    if (io::TimeSeriesRegistry::readers().contains(ext))
    {
        auto reader = io::open_time_series_reader(path.string(), args);
        LoadedMesh loaded;
        // Cast base geometry directly once (avoiding a full DynamicMesh copy).
        loaded.mesh = reader->mesh().cast<int64_t, double>();
        loaded.mesh.merge_complex();
        if (reader->num_steps() > 0)
        {
            TimeStep s0 = reader->read_step(0);
            s0.merge_complex(); // <name>_real / <name>_imag pairs -> complex <name>
            if (reader->num_steps() > 1)
            {
                apply_time_step(loaded.mesh, s0);
                loaded.step0 = std::move(s0);
                loaded.time_series = std::shared_ptr<io::TimeSeriesReader>(std::move(reader));
            }
            else
            {
                apply_time_step(loaded.mesh, std::move(s0));
                reader->close();
            }
        }
        else
        {
            reader->close();
        }
        return loaded;
    }

    if (!io::FormatRegistry::readers().contains(ext))
    {
        throw std::runtime_error("Unsupported file format '." + ext + "': " + path.string());
    }

    DynamicMesh mesh = io::read(path.string(), args);
    mesh.merge_complex(); // <name>_real / <name>_imag pairs (how VTU / Exodus store complex arrays) -> complex <name>
    return LoadedMesh{mesh.cast<int64_t, double>(), nullptr, std::nullopt};
}

} // namespace mesh_tools::viewer

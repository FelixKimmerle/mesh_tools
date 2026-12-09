#include "time_series.hpp"

#include <mesh_bem/core/types.hpp>

#include "core/harmonic.hpp"

#include <mesh.hpp>
#include <mesh_io.hpp>
#include <time_series.hpp>

#include <filesystem>
#include <format>

namespace mesh_tools::bem
{

std::vector<std::string> time_series(const std::string& input, const std::string& output,
                                     const TimeSeriesOptions& options)
{
    MESH_BEM_CHECK(options.steps_per_period > 0 && options.periods > 0, "time_series: steps and periods must be > 0");
    using IoMesh = mesh_tools::Mesh<mesh_tools::Dynamic, mesh_tools::Dynamic>;
    IoMesh source = mesh_tools::io::read(input);
    source.merge_complex();

    double frequency = options.frequency;
    if (frequency <= 0)
    {
        frequency = 1.0;
        const auto it = source.field_data.find("mesh_bem_frequency");
        if (it != source.field_data.end())
        {
            if (const auto* f = std::get_if<std::vector<double>>(&it->second.data); f && !f->empty())
            {
                frequency = f->front();
            }
        }
    }
    // the solver state (mesh_bem_* field data) belongs to the frequency domain result only
    for (auto it = source.field_data.begin(); it != source.field_data.end();)
    {
        it = it->first.rfind("mesh_bem_", 0) == 0 ? source.field_data.erase(it) : std::next(it);
    }

    // `output` with an Exodus II extension: one file; otherwise a ParaView collection
    // output.pvd + output_NNNN.vtu
    namespace fs = std::filesystem;
    const std::string ext = fs::path(output).extension().string();
    const bool exodus = ext == ".exo" || ext == ".e" || ext == ".ex2";
    const std::string path = exodus ? output : output + ".pvd";
    mesh_tools::io::IOArgs args;
    if (!exodus)
    {
        args["format"] = options.format;
    }
    auto writer = mesh_tools::io::open_time_series_writer(path, args);
    IoMesh geometry = source;
    geometry.point_data.clear();
    geometry.field_data.clear();
    for (auto& b : geometry.cell_blocks)
    {
        b.cell_data.clear();
    }
    writer->write_mesh(geometry);

    const auto source64 = source.cast<int64_t, double>();
    const int steps = options.steps_per_period * options.periods;
    std::vector<std::string> written;
    for (int k = 0; k < steps; ++k)
    {
        const mesh_tools::TimeStep step =
            proc::harmonic_time_step(source64, double(k) / (options.steps_per_period * frequency), frequency);
        writer->write_step(step);
        if (!exodus)
        {
            const fs::path p(path);
            written.push_back((p.parent_path() / std::format("{}_{:04d}.vtu", p.stem().string(), k)).string());
        }
    }
    writer->close();
    written.push_back(path);
    return written;
}

} // namespace mesh_tools::bem

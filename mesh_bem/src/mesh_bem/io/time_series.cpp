#include "time_series.hpp"

#include <mesh_bem/core/types.hpp>

#include <formats/io_vtu.hpp>
#include <mesh.hpp>
#include <mesh_io.hpp>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <mutex>

namespace mesh_tools::bem
{

namespace
{
using IoMesh = mesh_tools::Mesh<mesh_tools::Dynamic, mesh_tools::Dynamic>;

// complex fields -> real values at phase omega t; real fields are kept
void realise(std::unordered_map<std::string, mesh_tools::Field>& fields, double phase)
{
    const cplx rotation = std::exp(cplx(0, phase));
    for (auto& [name, field] : fields)
    {
        if (const auto* values = std::get_if<std::vector<std::complex<double>>>(&field.data))
        {
            std::vector<double> real(values->size());
            for (size_t i = 0; i < real.size(); ++i)
            {
                real[i] = ((*values)[i] * rotation).real();
            }
            field.data = std::move(real);
        }
    }
}
} // namespace

std::vector<std::string> time_series(const std::string& input, const std::string& output_prefix,
                                     const TimeSeriesOptions& options)
{
    static std::once_flag registered;
    std::call_once(registered, [] { mesh_tools::io::vtu::register_format(); });
    MESH_BEM_CHECK(options.steps_per_period > 0 && options.periods > 0, "time_series: steps and periods must be > 0");
    IoMesh source = mesh_tools::io::read(input);
    source.merge_complex();
    mesh_tools::merge_complex_fields(source.field_data);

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

    const double omega = 2 * pi * frequency;
    const int steps = options.steps_per_period * options.periods;
    std::vector<std::string> written;
    std::vector<double> times;
    mesh_tools::io::IOArgs args;
    args["format"] = options.format;
    args["compress"] = false;
    for (int k = 0; k < steps; ++k)
    {
        const double t = double(k) / (options.steps_per_period * frequency);
        IoMesh step = source;
        realise(step.point_data, omega * t);
        for (auto& block : step.cell_blocks)
        {
            realise(block.cell_data, omega * t);
        }
        realise(step.field_data, omega * t);
        char name[64];
        std::snprintf(name, sizeof name, "_%04d.vtu", k);
        const std::string path = output_prefix + name;
        mesh_tools::io::write(step, path, args);
        written.push_back(path);
        times.push_back(t);
    }
    const std::string pvd = output_prefix + ".pvd";
    std::ofstream out(pvd);
    out << "<?xml version=\"1.0\"?>\n<VTKFile type=\"Collection\" version=\"0.1\">\n  <Collection>\n";
    for (size_t k = 0; k < written.size(); ++k)
    {
        // file names relative to the .pvd
        const std::string file = std::filesystem::path(written[k]).filename().string();
        char line[512];
        std::snprintf(line, sizeof line, "    <DataSet timestep=\"%.12g\" part=\"0\" file=\"%s\"/>\n", times[k],
                      file.c_str());
        out << line;
    }
    out << "  </Collection>\n</VTKFile>\n";
    written.push_back(pvd);
    return written;
}

} // namespace mesh_tools::bem

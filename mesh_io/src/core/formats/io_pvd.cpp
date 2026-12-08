// ParaView PVD (.pvd) time-series collection support.
//
// Reads and writes <VTKFile type="Collection"> XML files referencing one .vtu
// file per time step, exposing them through the same TimeSeriesReader /
// TimeSeriesWriter interface as Exodus II (keeping only ONE base mesh in memory).
#include <formats/io_pvd.hpp>

#include <formats/io_vtu.hpp>
#include <pugixml.hpp>

#include <filesystem>
#include <format>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace mesh_tools::io::pvd
{

namespace
{

namespace fs = std::filesystem;

class PvdTimeSeriesReader final : public TimeSeriesReader
{
  public:
    PvdTimeSeriesReader(std::string path, IOArgs args) : m_path(std::move(path)), m_args(std::move(args))
    {
        // Strip file_format="pvd" so reading referenced .vtu files dispatches by their own extension.
        m_args.erase("file_format");

        pugi::xml_document doc;
        if (!doc.load_file(m_path.c_str()))
        {
            throw std::runtime_error(std::format("Cannot open/parse PVD file: '{}'", m_path));
        }

        const pugi::xml_node vtk_file = doc.child("VTKFile");
        if (std::string_view(vtk_file.attribute("type").value()) != "Collection")
        {
            throw std::runtime_error(std::format("Not a ParaView Collection (.pvd) file: '{}'", m_path));
        }

        const fs::path base_dir = fs::path(m_path).parent_path();
        for (pugi::xml_node ds = vtk_file.child("Collection").child("DataSet"); ds; ds = ds.next_sibling("DataSet"))
        {
            const std::string rel = ds.attribute("file").value();
            if (rel.empty())
            {
                continue;
            }
            const fs::path target = fs::path(rel).is_absolute() ? fs::path(rel) : (base_dir / rel);
            m_files.push_back(target.string());
            m_times.push_back(ds.attribute("timestep").as_double(static_cast<double>(m_times.size())));
        }

        if (!m_files.empty())
        {
            // Read step 0 once for the base geometry AND cache step 0's fields so
            // read_step(0) doesn't re-read and decompress step 0 from disk.
            m_mesh = io::read(m_files[0], m_args);
            TimeStep s0;
            s0.time = m_times[0];
            s0.point_data = std::move(m_mesh.point_data);
            s0.field_data = std::move(m_mesh.field_data);
            s0.cell_data.reserve(m_mesh.cell_blocks.size());
            for (auto& blk : m_mesh.cell_blocks)
            {
                s0.cell_data.push_back(std::move(blk.cell_data));
            }
            m_step0 = std::move(s0);
        }
    }

    const DynamicMesh& mesh() const override
    {
        return m_mesh;
    }

    size_t num_steps() const override
    {
        return m_files.size();
    }

    const std::vector<double>& times() const override
    {
        return m_times;
    }

    TimeStep read_step(size_t step_index) const override
    {
        if (step_index >= m_files.size())
        {
            throw std::out_of_range(std::format("PVD step {} out of range (collection has {} steps): '{}'", step_index,
                                                m_files.size(), m_path));
        }
        if (step_index == 0 && m_step0.has_value())
        {
            return *m_step0;
        }

        DynamicMesh frame = io::read(m_files[step_index], m_args);
        TimeStep step;
        step.time = m_times[step_index];
        step.point_data = std::move(frame.point_data);
        step.field_data = std::move(frame.field_data);
        step.cell_data.reserve(frame.cell_blocks.size());
        for (auto& blk : frame.cell_blocks)
        {
            step.cell_data.push_back(std::move(blk.cell_data));
        }
        return step;
    }

    void close() override
    {
        m_step0.reset();
    }

  private:
    std::string m_path;
    IOArgs m_args;
    DynamicMesh m_mesh;
    std::optional<TimeStep> m_step0;
    std::vector<std::string> m_files;
    std::vector<double> m_times;
};

class PvdTimeSeriesWriter final : public TimeSeriesWriter
{
  public:
    PvdTimeSeriesWriter(std::string path, IOArgs args) : m_path(std::move(path)), m_args(std::move(args))
    {
        // Strip file_format="pvd" so forwarded VTU writes use VTU format cleanly.
        m_args.erase("file_format");
    }

    ~PvdTimeSeriesWriter() override
    {
        if (m_open)
        {
            try
            {
                close();
            }
            catch (...)
            {
            }
        }
    }

    void write_mesh(const DynamicMesh& mesh) override
    {
        m_base_mesh = mesh;
        m_base_mesh.point_data.clear();
        m_base_mesh.field_data.clear();
        for (auto& blk : m_base_mesh.cell_blocks)
        {
            blk.cell_data.clear();
        }
        m_mesh_set = true;
        m_open = true;
    }

    void write_step(const TimeStep& step) override
    {
        if (!m_mesh_set)
        {
            throw std::runtime_error("PvdTimeSeriesWriter: call write_mesh() before write_step().");
        }

        // Apply step fields directly onto m_base_mesh (no points/connectivity copy per step).
        apply_time_step(m_base_mesh, step);

        const fs::path pvd_path(m_path);
        const std::string rel_name = std::format("{}_{:04d}.vtu", pvd_path.stem().string(), m_entries.size());
        const fs::path vtu_path =
            pvd_path.parent_path().empty() ? fs::path(rel_name) : (pvd_path.parent_path() / rel_name);
        vtu::write_vtu(m_base_mesh, vtu_path.string(), m_args);
        m_entries.emplace_back(step.time, rel_name);
    }

    void close() override
    {
        if (!m_open)
        {
            return;
        }
        m_open = false;

        pugi::xml_document doc;
        pugi::xml_node decl = doc.append_child(pugi::node_declaration);
        decl.append_attribute("version") = "1.0";
        pugi::xml_node vtk_file = doc.append_child("VTKFile");
        vtk_file.append_attribute("type") = "Collection";
        vtk_file.append_attribute("version") = "0.1";
        vtk_file.append_attribute("byte_order") = "LittleEndian";
        pugi::xml_node col = vtk_file.append_child("Collection");
        for (const auto& [t, file] : m_entries)
        {
            pugi::xml_node ds = col.append_child("DataSet");
            ds.append_attribute("timestep") = std::format("{:.17g}", t).c_str();
            ds.append_attribute("part") = "0";
            ds.append_attribute("file") = file.c_str();
        }
        if (!doc.save_file(m_path.c_str(), "  "))
        {
            throw std::runtime_error(std::format("Failed to write PVD file: '{}'", m_path));
        }
    }

  private:
    std::string m_path;
    IOArgs m_args;
    DynamicMesh m_base_mesh;
    bool m_mesh_set = false;
    bool m_open = false;
    std::vector<std::pair<double, std::string>> m_entries;
};

} // namespace

std::unique_ptr<TimeSeriesReader> open_pvd_reader(const std::string& filepath, const IOArgs& args)
{
    return std::make_unique<PvdTimeSeriesReader>(filepath, args);
}

std::unique_ptr<TimeSeriesWriter> open_pvd_writer(const std::string& filepath, const IOArgs& args)
{
    return std::make_unique<PvdTimeSeriesWriter>(filepath, args);
}

DynamicMesh read_pvd(const std::string& filepath, const IOArgs& args)
{
    auto reader = open_pvd_reader(filepath, args);
    DynamicMesh mesh = reader->mesh();
    const size_t n = reader->num_steps();
    if (n > 0)
    {
        int req = 0;
        if (auto it = args.find("step"); it != args.end())
        {
            req = std::get<int>(it->second);
        }
        if (req < 0)
        {
            req = static_cast<int>(n) + req;
        }
        if (req < 0 || static_cast<size_t>(req) >= n)
        {
            throw std::out_of_range(std::format("PVD step {} out of range (collection has {} steps).", req, n));
        }
        TimeStep step = reader->read_step(static_cast<size_t>(req));
        mesh.point_data = std::move(step.point_data);
        mesh.field_data = std::move(step.field_data);
        for (size_t b = 0; b < mesh.cell_blocks.size() && b < step.cell_data.size(); ++b)
        {
            mesh.cell_blocks[b].cell_data = std::move(step.cell_data[b]);
        }
    }
    return mesh;
}

void write_pvd(const DynamicMesh& mesh, const std::string& filepath, const IOArgs& args)
{
    auto writer = open_pvd_writer(filepath, args);
    writer->write_mesh(mesh);
    TimeStep step;
    if (auto it = args.find("time"); it != args.end())
    {
        if (const auto* d = std::get_if<double>(&it->second))
        {
            step.time = *d;
        }
        else if (const auto* i = std::get_if<int>(&it->second))
        {
            step.time = static_cast<double>(*i);
        }
    }
    step.point_data = mesh.point_data;
    step.field_data = mesh.field_data;
    for (const auto& blk : mesh.cell_blocks)
    {
        step.cell_data.push_back(blk.cell_data);
    }
    writer->write_step(step);
    writer->close();
}

void register_format()
{
    FormatRegistry::readers()["pvd"] = read_pvd;
    FormatRegistry::writers()["pvd"] = write_pvd;
    TimeSeriesRegistry::readers()["pvd"] = open_pvd_reader;
    TimeSeriesRegistry::writers()["pvd"] = open_pvd_writer;
}

} // namespace mesh_tools::io::pvd

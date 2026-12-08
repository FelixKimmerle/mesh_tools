#pragma once

// Time-series mesh representation and streaming I/O interfaces.
//
// Geometry and topology are stored ONCE in a Mesh; each TimeStep holds only
// the timestamp and the fields that vary over time (point_data, per-block
// cell_data indexed identically to Mesh::cell_blocks, and whole-mesh
// field_data).
//
// Two access patterns are supported:
//   1. In-memory:   DynamicTimeSeries via io::read_time_series() / io::write_time_series()
//   2. Streaming / random access: io::open_time_series_reader() / io::open_time_series_writer()
//      (reads / writes geometry once, then loads or appends one step at a time).

#include "mesh.hpp"
#include "mesh_io.hpp"

#include <cstddef>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace mesh_tools
{

// Data for a single point in time, associated with a fixed base Mesh.
struct TimeStep
{
    double time = 0.0;
    std::unordered_map<std::string, Field> point_data;
    // Per-block cell data: cell_data[block_index][field_name], matching Mesh::cell_blocks.
    std::vector<std::unordered_map<std::string, Field>> cell_data;
    // Whole-mesh / global variables at this time step.
    std::unordered_map<std::string, Field> field_data;

    void merge_complex()
    {
        merge_complex_fields(point_data);
        for (auto& block_fields : cell_data)
        {
            merge_complex_fields(block_fields);
        }
        merge_complex_fields(field_data);
    }
};

// Copies a TimeStep's fields onto `target` without touching points or connectivity.
template <typename T_INDEX, typename T_COORDS>
inline void apply_time_step(Mesh<T_INDEX, T_COORDS>& target, const TimeStep& step)
{
    target.point_data = step.point_data;
    target.field_data = step.field_data;
    for (size_t b = 0; b < target.cell_blocks.size(); ++b)
    {
        if (b < step.cell_data.size())
        {
            target.cell_blocks[b].cell_data = step.cell_data[b];
        }
        else
        {
            target.cell_blocks[b].cell_data.clear();
        }
    }
}

// Moves a TimeStep's fields onto `target` without touching points or connectivity.
template <typename T_INDEX, typename T_COORDS>
inline void apply_time_step(Mesh<T_INDEX, T_COORDS>& target, TimeStep&& step)
{
    target.point_data = std::move(step.point_data);
    target.field_data = std::move(step.field_data);
    for (size_t b = 0; b < target.cell_blocks.size(); ++b)
    {
        if (b < step.cell_data.size())
        {
            target.cell_blocks[b].cell_data = std::move(step.cell_data[b]);
        }
        else
        {
            target.cell_blocks[b].cell_data.clear();
        }
    }
}

// One base Mesh (geometry + cell blocks stored once) plus a sequence of
// lightweight TimeSteps carrying the time-varying fields.
template <typename T_INDEX = Dynamic, typename T_COORDS = Dynamic> class TimeSeries
{
  public:
    Mesh<T_INDEX, T_COORDS> mesh;
    std::vector<TimeStep> steps;

    size_t num_steps() const noexcept
    {
        return steps.size();
    }

    bool empty() const noexcept
    {
        return steps.empty();
    }

    std::vector<double> times() const
    {
        std::vector<double> out;
        out.reserve(steps.size());
        for (const auto& s : steps)
        {
            out.push_back(s.time);
        }
        return out;
    }

    // Copies step `index`'s data onto `target` without touching points or connectivity.
    void apply_step(size_t index, Mesh<T_INDEX, T_COORDS>& target) const
    {
        apply_time_step(target, steps.at(index));
    }

    // Applies step `index`'s data onto this TimeSeries's own `mesh`.
    void apply_step(size_t index)
    {
        apply_step(index, mesh);
    }

    void merge_complex()
    {
        mesh.merge_complex();
        for (auto& step : steps)
        {
            step.merge_complex();
        }
    }

    template <typename U_INDEX, typename U_COORDS> TimeSeries<U_INDEX, U_COORDS> cast() const
    {
        TimeSeries<U_INDEX, U_COORDS> res;
        res.mesh = mesh.template cast<U_INDEX, U_COORDS>();
        res.steps = steps;
        return res;
    }

    TimeSeries<Dynamic, Dynamic> to_dynamic() const
    {
        if constexpr (std::is_same_v<T_INDEX, Dynamic> && std::is_same_v<T_COORDS, Dynamic>)
        {
            return *this;
        }
        else
        {
            TimeSeries<Dynamic, Dynamic> res;
            res.mesh = mesh.to_dynamic();
            res.steps = steps;
            return res;
        }
    }
};

using DynamicTimeSeries = TimeSeries<Dynamic, Dynamic>;

namespace io
{

// Random-access reader for time-series mesh files (e.g. Exodus II).
// Reads the base geometry / topology once; individual steps are loaded on demand.
class TimeSeriesReader
{
  public:
    virtual ~TimeSeriesReader() = default;

    // The fixed mesh geometry and cell blocks (without step data).
    virtual const DynamicMesh& mesh() const = 0;
    virtual size_t num_steps() const = 0;
    virtual const std::vector<double>& times() const = 0;

    // Reads the fields of 0-based step `step_index`.
    virtual TimeStep read_step(size_t step_index) const = 0;

    virtual void close() = 0;
};

// Streaming writer for time-series mesh files (e.g. Exodus II).
// Call write_mesh() once, then write_step() for each time step.
class TimeSeriesWriter
{
  public:
    virtual ~TimeSeriesWriter() = default;

    virtual void write_mesh(const DynamicMesh& mesh) = 0;
    virtual void write_step(const TimeStep& step) = 0;
    virtual void close() = 0;
};

using TimeSeriesReaderFactory = std::unique_ptr<TimeSeriesReader> (*)(const std::string&, const IOArgs&);
using TimeSeriesWriterFactory = std::unique_ptr<TimeSeriesWriter> (*)(const std::string&, const IOArgs&);

class TimeSeriesRegistry
{
  public:
    static std::unordered_map<std::string, TimeSeriesReaderFactory>& readers()
    {
        static std::unordered_map<std::string, TimeSeriesReaderFactory> instance;
        return instance;
    }
    static std::unordered_map<std::string, TimeSeriesWriterFactory>& writers()
    {
        static std::unordered_map<std::string, TimeSeriesWriterFactory> instance;
        return instance;
    }
};

inline std::unique_ptr<TimeSeriesReader> open_time_series_reader(const std::string& filepath, const IOArgs& args = {})
{
    register_builtin_formats();
    const std::string ext = resolve_format(filepath, args);
    const auto& readers = TimeSeriesRegistry::readers();
    const auto it = readers.find(ext);
    if (it == readers.end())
    {
        throw std::runtime_error("No time-series reader registered for extension '" + ext + "' (file: '" + filepath +
                                 "').");
    }
    return it->second(filepath, args);
}

inline std::unique_ptr<TimeSeriesWriter> open_time_series_writer(const std::string& filepath, const IOArgs& args = {})
{
    register_builtin_formats();
    const std::string ext = resolve_format(filepath, args);
    const auto& writers = TimeSeriesRegistry::writers();
    const auto it = writers.find(ext);
    if (it == writers.end())
    {
        throw std::runtime_error("No time-series writer registered for extension '" + ext + "' (file: '" + filepath +
                                 "').");
    }
    return it->second(filepath, args);
}

inline DynamicTimeSeries read_time_series(const std::string& filepath, const IOArgs& args = {})
{
    auto reader = open_time_series_reader(filepath, args);
    DynamicTimeSeries ts;
    ts.mesh = reader->mesh();
    const size_t n = reader->num_steps();
    ts.steps.reserve(n);
    for (size_t i = 0; i < n; ++i)
    {
        ts.steps.push_back(reader->read_step(i));
    }
    reader->close();
    return ts;
}

template <typename T_INDEX, typename T_COORDS>
inline void write_time_series(const TimeSeries<T_INDEX, T_COORDS>& ts, const std::string& filepath,
                              const IOArgs& args = {})
{
    auto writer = open_time_series_writer(filepath, args);
    if constexpr (std::is_same_v<T_INDEX, Dynamic> && std::is_same_v<T_COORDS, Dynamic>)
    {
        writer->write_mesh(ts.mesh);
    }
    else
    {
        writer->write_mesh(ts.mesh.to_dynamic());
    }
    for (const auto& step : ts.steps)
    {
        writer->write_step(step);
    }
    writer->close();
}

} // namespace io
} // namespace mesh_tools

#pragma once

#include <mesh.hpp>
#include <mesh_io.hpp>
#include <time_series.hpp>

#include <memory>
#include <string>

namespace mesh_tools::io::exodus
{

// Registers Exodus II extensions (.e, .exo, .ex2, .g, .gen, .exodus) for both
// single-mesh and time-series I/O.
void register_format();

// Single-mesh convenience API. `args` supports:
//   - "step" (int, default 0): 0-based time step to read (-1 = last step)
//   - "skip_unsupported_cells" (bool, default false)
//   - "merge_complex" (bool, default false)
//   - "group_vectors" (bool, default true): group <name>X/<name>Y/<name>Z,
//     <name>_x/_y/_z, and <name>_0/_1/... scalar variables back into multi-component fields
DynamicMesh read_exodus(const std::string& filepath, const IOArgs& args = {});

// Writes a single mesh; if it carries point_data, cell_data, or field_data,
// writes them as time step 0 (time controlled by "time" double arg, default 0.0).
// Supports "compression_level" (int 0..9, default 0) and "title" (string).
void write_exodus(const DynamicMesh& mesh, const std::string& filepath, const IOArgs& args = {});

// Streaming / random-access time-series API.
std::unique_ptr<TimeSeriesReader> open_exodus_reader(const std::string& filepath, const IOArgs& args = {});
std::unique_ptr<TimeSeriesWriter> open_exodus_writer(const std::string& filepath, const IOArgs& args = {});

} // namespace mesh_tools::io::exodus

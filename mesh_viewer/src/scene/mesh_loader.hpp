#pragma once

#include "core/mesh_types.hpp"
#include "time_series.hpp"

#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

// Registers all mesh_io formats (idempotent, thread-safe).
void register_mesh_formats();

// File extensions (without dot, lower case) mesh_io can read.
std::vector<std::string> readable_extensions();

// Result of loading a file: the mesh (at step 0 for time series) plus an optional
// open TimeSeriesReader when the file contains more than one time step.
struct LoadedMesh
{
    proc::Mesh64 mesh;
    std::shared_ptr<io::TimeSeriesReader> time_series;
    std::optional<TimeStep> step0;
};

// Reads a static mesh or time-series file with mesh_io and converts it to the
// mesh_proc working type. Cells mesh_io cannot represent are skipped (warning).
// Throws std::runtime_error with a readable message on failure.
LoadedMesh load_mesh_or_series(const std::filesystem::path& path);

} // namespace mesh_tools::viewer

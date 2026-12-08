#pragma once

#include <mesh.hpp>
#include <mesh_io.hpp>
#include <time_series.hpp>

#include <memory>
#include <string>

namespace mesh_tools::io::pvd
{

// Registers ParaView .pvd collection format (both single-mesh and time-series I/O).
void register_format();

DynamicMesh read_pvd(const std::string& filepath, const IOArgs& args = {});
void write_pvd(const DynamicMesh& mesh, const std::string& filepath, const IOArgs& args = {});

std::unique_ptr<TimeSeriesReader> open_pvd_reader(const std::string& filepath, const IOArgs& args = {});
std::unique_ptr<TimeSeriesWriter> open_pvd_writer(const std::string& filepath, const IOArgs& args = {});

} // namespace mesh_tools::io::pvd

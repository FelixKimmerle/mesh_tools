#pragma once
// The command layer of mesh_bem: every workflow (mesh info, mesh generation, the solvers)
// is a function from a set of named options to a JSON summary, plus the files it writes.
// The command line tool, the Python module and the MCP server all go through here, so a
// run is described by data only:
//
//   mesh_bem eddy3d --mesh ring.vtu --frequency 50 --conductor domain=1,sigma=5.8e7
//                --coil 0,0,0.05,0,0,1,0.1,1 --out result.vtu
//   mesh_bem run config.json                    (the same options as a JSON object)
#include <map>
#include <string>
#include <vector>

namespace mesh_tools::bem::app
{

// option name -> values (repeatable options keep every occurrence)
using Options = std::map<std::string, std::vector<std::string>>;

Options parse_command_line(int argc, const char* const* argv, int first = 1);
Options options_from_json_file(const std::string& path);

// runs `command` ("info", "generate", "transmission", "eddy2d", "eddy3d") and returns a
// JSON summary; throws mesh_tools::bem::Error with a readable message on bad input
std::string run_command(const std::string& command, const Options& options);

std::string help(const std::string& command = "");

} // namespace mesh_tools::bem::app

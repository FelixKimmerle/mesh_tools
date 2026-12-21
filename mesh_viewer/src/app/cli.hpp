#pragma once

#include <string>

namespace mesh_tools::viewer
{

// The mesh_viewer command line: parses the options (--help lists them), opens the window and
// runs until it is closed. Returns the exit code. Used by the executable and by the Python
// package's `mesh-viewer` command (`python -m mesh_viewer`).
// `fatal_error` (optional) receives the message, also logged, when the viewer could not run.
int run_cli(int argc, const char* const* argv, std::string* fatal_error = nullptr);

} // namespace mesh_tools::viewer

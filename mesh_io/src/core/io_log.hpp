#pragma once

#include "log/log.hpp"

namespace mesh_tools::io
{
// Log channel of mesh_io; where messages end up is decided by the application.
inline constexpr logging::Channel io_log{"mesh_io"};
} // namespace mesh_tools::io

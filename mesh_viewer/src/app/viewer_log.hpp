#pragma once

#include "log/log.hpp"

namespace mesh_tools::viewer
{
// Log channels of the viewer (see mesh_common log/log.hpp).
inline constexpr logging::Channel viewer_log{"viewer"};
inline constexpr logging::Channel vulkan_log{"vulkan"};
} // namespace mesh_tools::viewer

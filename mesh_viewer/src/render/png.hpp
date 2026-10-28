#pragma once

#include <cstdint>
#include <filesystem>
#include <span>

namespace mesh_tools::viewer
{

// Writes an RGBA8 image (rows top to bottom) as PNG. Returns false on errors.
bool write_png(const std::filesystem::path& path, uint32_t width, uint32_t height, std::span<const uint8_t> rgba);

} // namespace mesh_tools::viewer

#pragma once

#include <cstdint>
#include <filesystem>
#include <span>
#include <vector>

namespace mesh_tools::viewer
{

// An RGBA8 image (rows top to bottom) as PNG file contents; empty on errors.
std::vector<uint8_t> encode_png(uint32_t width, uint32_t height, std::span<const uint8_t> rgba);
// Writes an RGBA8 image (rows top to bottom) as PNG. Returns false on errors.
bool write_png(const std::filesystem::path& path, uint32_t width, uint32_t height, std::span<const uint8_t> rgba);

} // namespace mesh_tools::viewer

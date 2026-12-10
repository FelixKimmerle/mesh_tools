#include "png.hpp"

#include <zlib.h>

#include <array>
#include <fstream>
#include <string_view>
#include <vector>

namespace mesh_tools::viewer
{

namespace
{
void put_u32(std::vector<uint8_t>& out, uint32_t v)
{
    for (int shift = 24; shift >= 0; shift -= 8)
    {
        out.push_back(uint8_t(v >> shift));
    }
}

// Length, type, data, CRC over type + data.
void put_chunk(std::vector<uint8_t>& out, std::string_view type, std::span<const uint8_t> data)
{
    put_u32(out, uint32_t(data.size()));
    const size_t type_pos = out.size();
    out.insert(out.end(), type.begin(), type.end());
    out.insert(out.end(), data.begin(), data.end());
    put_u32(out, uint32_t(crc32(0, out.data() + type_pos, uInt(out.size() - type_pos))));
}
} // namespace

std::vector<uint8_t> encode_png(uint32_t width, uint32_t height, std::span<const uint8_t> rgba)
{
    if (rgba.size() < size_t(width) * height * 4)
    {
        return {};
    }

    // Raw scanlines with filter byte 0 (none), deflated.
    const size_t row = size_t(width) * 4;
    std::vector<uint8_t> raw;
    raw.reserve((row + 1) * height);
    for (uint32_t y = 0; y < height; ++y)
    {
        raw.push_back(0);
        raw.insert(raw.end(), rgba.begin() + y * row, rgba.begin() + (y + 1) * row);
    }
    uLongf packed_size = compressBound(uLong(raw.size()));
    std::vector<uint8_t> packed(packed_size);
    if (compress2(packed.data(), &packed_size, raw.data(), uLong(raw.size()), 6) != Z_OK)
    {
        return {};
    }
    packed.resize(packed_size);

    std::vector<uint8_t> out = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1a, '\n'};
    std::vector<uint8_t> header;
    put_u32(header, width);
    put_u32(header, height);
    header.insert(header.end(), {8, 6, 0, 0, 0}); // 8 bit, RGBA, deflate, adaptive filtering, no interlace
    put_chunk(out, "IHDR", header);
    put_chunk(out, "IDAT", packed);
    put_chunk(out, "IEND", {});
    return out;
}

bool write_png(const std::filesystem::path& path, uint32_t width, uint32_t height, std::span<const uint8_t> rgba)
{
    const std::vector<uint8_t> out = encode_png(width, height, rgba);
    if (out.empty())
    {
        return false;
    }
    std::ofstream file(path, std::ios::binary);
    file.write(reinterpret_cast<const char*>(out.data()), std::streamsize(out.size()));
    return bool(file);
}

} // namespace mesh_tools::viewer

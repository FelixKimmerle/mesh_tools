#pragma once

// Binary DataArrays of VTU files (inline base64, appended base64 or raw):
// decoding and encoding, including zlib compression. Internal to the VTU reader /
// writer.
//
// Every binary DataArray (inline or appended) starts with a header of
// `header_type` words (UInt32 or UInt64):
//   uncompressed: [number of bytes][data]
//   compressed:   [#blocks][block size][last block size (0 = full)][compressed size of each block][blocks...]
//
// Inline / base64-appended data is base64 encoded. vtkXMLWriter encodes the
// header and the data as separate base64 segments (each with its own padding)
// while other writers encode everything in one go. Decoding group by group
// (4 chars -> up to 3 bytes) handles both transparently.

#include <bit>
#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

namespace mesh_tools::io::vtu::detail
{

// How the binary data of a file is laid out.
struct BinaryLayout
{
    size_t header_bytes = 4; // 4: UInt32 headers, 8: UInt64 headers
    bool big_endian = false;
    bool compressed = false;
};

constexpr bool host_is_big_endian()
{
    return std::endian::native == std::endian::big;
}

// Reverses the bytes of `count` elements of `element_size` bytes each.
void byteswap_inplace(unsigned char* data, size_t element_size, size_t count);

// Decodes one binary DataArray (header + payload) starting at the beginning of
// `base64` (inline data, or appended data from its offset), returns the uncompressed bytes.
std::vector<unsigned char> read_binary_base64(std::string_view base64, const BinaryLayout& layout);
// Same for raw appended data (encoding="raw").
std::vector<unsigned char> read_binary_raw(std::string_view bytes, const BinaryLayout& layout);

// Encodes `num_bytes` of data as one base64 binary DataArray (header + payload,
// optionally zlib compressed in VTK's 32 KB blocks), little endian headers of
// `header_bytes` (4 or 8).
std::string compress_and_encode(const unsigned char* data, size_t num_bytes, bool compress_data, size_t header_bytes);

} // namespace mesh_tools::io::vtu::detail

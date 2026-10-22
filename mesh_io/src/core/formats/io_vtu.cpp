#include <formats/io_vtu.hpp>
#include <iostream>
#include <mesh.hpp>
#include <mesh_io.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <charconv>
#include <complex>
#include <cstdint>
#include <cstring>
#include <format>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <optional>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <base64.h>
#include <io_log.hpp>
#include <parallel/parallel.hpp>
#include <polygon.hpp>
#include <pugixml.hpp>
#include <zlib.h>

namespace mesh_tools::io::vtu
{
namespace
{

template <typename T> const char* vtu_type_str()
{
    if constexpr (std::is_same_v<T, int8_t>)
        return "Int8";
    if constexpr (std::is_same_v<T, uint8_t>)
        return "UInt8";
    if constexpr (std::is_same_v<T, int16_t>)
        return "Int16";
    if constexpr (std::is_same_v<T, uint16_t>)
        return "UInt16";
    if constexpr (std::is_same_v<T, int32_t>)
        return "Int32";
    if constexpr (std::is_same_v<T, uint32_t>)
        return "UInt32";
    if constexpr (std::is_same_v<T, int64_t>)
        return "Int64";
    if constexpr (std::is_same_v<T, uint64_t>)
        return "UInt64";
    if constexpr (std::is_same_v<T, float>)
        return "Float32";
    if constexpr (std::is_same_v<T, double>)
        return "Float64";
    throw std::runtime_error("Unsupported VTU type mapping.");
}

enum class VTK_ElementType : uint8_t
{
    VERTEX = 1,
    POLY_VERTEX,
    LINE,
    POLY_LINE,
    TRIANGLE,
    TRIANGLE_STRIP,
    POLYGON,
    PIXEL,
    QUAD,
    TETRA,
    VOXEL,
    HEXAHEDRON,
    WEDGE,
    PYRAMID,
    PENTAGONAL_PRISM,
    HEXAGONAL_PRISM,
    END_OF_ENUM,
};

[[nodiscard]] constexpr std::optional<VTK_ElementType> to_vtk_element_type(uint8_t raw_value) noexcept
{
    constexpr uint8_t kMin = static_cast<uint8_t>(VTK_ElementType::VERTEX);
    constexpr uint8_t kMax = static_cast<uint8_t>(VTK_ElementType::END_OF_ENUM) - 1;

    if (raw_value >= kMin && raw_value <= kMax)
    {
        return static_cast<VTK_ElementType>(raw_value);
    }
    return std::nullopt;
}

[[nodiscard]] ElementType vtk_to_element(VTK_ElementType vtk_type)
{
    using namespace elements;
    switch (vtk_type)
    {
    case VTK_ElementType::VERTEX:
        return Point;
    case VTK_ElementType::LINE:
        return Line;
    case VTK_ElementType::TRIANGLE:
        return Triangle;
    case VTK_ElementType::QUAD:
    case VTK_ElementType::PIXEL:
        return Quad;
    case VTK_ElementType::TETRA:
        return Tet;
    case VTK_ElementType::HEXAHEDRON:
    case VTK_ElementType::VOXEL:
        return Hex;
    case VTK_ElementType::WEDGE:
        return Wedge;
    case VTK_ElementType::PYRAMID:
        return Pyramid;
    default:
        throw std::runtime_error(std::format("Unsupported VTK cell type: {}", std::to_underlying(vtk_type)));
    }
}

VTK_ElementType element_to_vtk(const ElementType& el, bool use_pixel_voxel)
{
    using namespace elements;
    if (el.order == 1)
    {
        if (el.dim == 0)
            return VTK_ElementType::VERTEX;
        if (el.dim == 1)
            return VTK_ElementType::LINE;
        if (el.dim == 2)
        {
            if (el.topology_bits == Triangle.topology_bits)
                return VTK_ElementType::TRIANGLE;
            if (el.topology_bits == Quad.topology_bits)
                return use_pixel_voxel ? VTK_ElementType::PIXEL : VTK_ElementType::QUAD;
        }
        if (el.dim == 3)
        {
            if (el.topology_bits == Tet.topology_bits)
                return VTK_ElementType::TETRA;
            if (el.topology_bits == Pyramid.topology_bits)
                return VTK_ElementType::PYRAMID;
            if (el.topology_bits == Wedge.topology_bits)
                return VTK_ElementType::WEDGE;
            if (el.topology_bits == Hex.topology_bits)
                return use_pixel_voxel ? VTK_ElementType::VOXEL : VTK_ElementType::HEXAHEDRON;
        }
    }
    throw std::runtime_error(std::format("Unsupported ElementType for VTU export: {}", el.get_friendly_name()));
}

// Internal node order is defined by generate_primitive_mesh():
//   prism step duplicates the base cell:  [b0..bn, b0+e_z..bn+e_z]
//   quad/hex base in "prism order":       (0,0) (1,0) (0,1) (1,1)
// This matches the VTK PIXEL/VOXEL bit order (x fastest), so only the
// elements VTK walks as a ring (QUAD/PYRAMID/HEXAHEDRON) need a permutation.
// All non-identity entries are involutions -> one table for both directions.
std::span<const int> get_vtk_permutation(VTK_ElementType vtk_type)
{
    static constexpr int quad[] = {0, 1, 3, 2};
    static constexpr int pyramid[] = {0, 1, 3, 2, 4};
    static constexpr int hexahedron[] = {0, 1, 3, 2, 4, 5, 7, 6};
    switch (vtk_type)
    {
    case VTK_ElementType::QUAD:
        return quad;
    case VTK_ElementType::PYRAMID:
        return pyramid;
    case VTK_ElementType::HEXAHEDRON:
        return hexahedron;
    default:
        return {}; // VERTEX, LINE, TRIANGLE, TETRA, WEDGE, PIXEL, VOXEL: identity
    }
}

// Types that map 1:1 onto one of our element types (possibly permuted).
// Everything else is a compound type that must be decomposed.
constexpr bool is_direct_vtk_type(VTK_ElementType t)
{
    switch (t)
    {
    case VTK_ElementType::VERTEX:
    case VTK_ElementType::LINE:
    case VTK_ElementType::TRIANGLE:
    case VTK_ElementType::PIXEL:
    case VTK_ElementType::QUAD:
    case VTK_ElementType::TETRA:
    case VTK_ElementType::VOXEL:
    case VTK_ElementType::HEXAHEDRON:
    case VTK_ElementType::WEDGE:
    case VTK_ElementType::PYRAMID:
        return true;
    default:
        return false;
    }
}

// Decomposition of one compound VTK cell into cells of a supported element
// type. Child node indices are 0-based within the parent cell's slice of
// the connectivity array, already in our internal node order.
struct DecomposedCell
{
    ElementType element;
    std::vector<std::vector<int64_t>> children;
};

DecomposedCell decompose_vtk_cell(VTK_ElementType t, size_t n_in)
{
    using namespace elements;
    switch (t)
    {
    case VTK_ElementType::POLY_VERTEX: {
        DecomposedCell d{Point, {}};
        d.children.reserve(n_in);
        for (size_t k = 0; k < n_in; ++k)
            d.children.push_back({static_cast<int64_t>(k)});
        return d;
    }
    case VTK_ElementType::POLY_LINE: {
        if (n_in < 2)
            throw std::runtime_error("VTK_POLY_LINE needs at least 2 points.");
        DecomposedCell d{Line, {}};
        d.children.reserve(n_in - 1);
        for (size_t k = 0; k + 1 < n_in; ++k)
            d.children.push_back({static_cast<int64_t>(k), static_cast<int64_t>(k + 1)});
        return d;
    }
    case VTK_ElementType::TRIANGLE_STRIP: {
        if (n_in < 3)
            throw std::runtime_error("VTK_TRIANGLE_STRIP needs at least 3 points.");
        DecomposedCell d{Triangle, {}};
        d.children.reserve(n_in - 2);
        for (size_t k = 0; k + 2 < n_in; ++k)
        {
            // The first two nodes alternate so all triangles keep the same
            // winding along the strip.
            if (k % 2 == 0)
                d.children.push_back(
                    {static_cast<int64_t>(k), static_cast<int64_t>(k + 1), static_cast<int64_t>(k + 2)});
            else
                d.children.push_back(
                    {static_cast<int64_t>(k + 1), static_cast<int64_t>(k), static_cast<int64_t>(k + 2)});
        }
        return d;
    }
    case VTK_ElementType::PENTAGONAL_PRISM: {
        if (n_in != 10)
            throw std::runtime_error("VTK_PENTAGONAL_PRISM must have 10 nodes.");
        // VTK order: base ring 0-4, then top ring 5-9 (same for each node).
        // Fan-triangulate the ring from node 0 -> 3 wedges.
        return {Wedge, {{0, 1, 2, 5, 6, 7}, {0, 2, 3, 5, 7, 8}, {0, 3, 4, 5, 8, 9}}};
    }
    case VTK_ElementType::HEXAGONAL_PRISM: {
        if (n_in != 12)
            throw std::runtime_error("VTK_HEXAGONAL_PRISM must have 12 nodes.");
        // VTK order: base ring 0-5, then top ring 6-11.
        // Fan-triangulate the ring from node 0 -> 4 wedges.
        return {Wedge, {{0, 1, 2, 6, 7, 8}, {0, 2, 3, 6, 8, 9}, {0, 3, 4, 6, 9, 10}, {0, 4, 5, 6, 10, 11}}};
    }
    case VTK_ElementType::POLYGON:
        // Needs the node coordinates: handled by decompose_polygon().
        throw std::logic_error("VTK_POLYGON must be decomposed with decompose_polygon().");
    default:
        throw std::runtime_error(std::format("Unsupported VTK cell type: {}", std::to_underlying(t)));
    }
}

// Triangulates a VTK_POLYGON (any number of nodes, convex or concave) by ear
// clipping in its plane. `node_coords(k)` returns the coordinates of the k-th
// node of the cell.
template <typename NodeCoords> DecomposedCell decompose_polygon(size_t n_in, NodeCoords&& node_coords)
{
    if (n_in < 3)
        throw std::runtime_error("VTK_POLYGON needs at least 3 points.");
    std::vector<std::array<double, 3>> loop(n_in);
    for (size_t k = 0; k < n_in; ++k)
        loop[k] = node_coords(k);
    DecomposedCell d{elements::Triangle, {}};
    for (const auto& t : triangulate_polygon(loop))
        d.children.push_back({t[0], t[1], t[2]});
    return d;
}

// =============================================================================
// VTK binary data blocks
// =============================================================================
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

constexpr uint32_t VTK_BLOCK_SIZE = 32768; // vtkXMLWriter default
constexpr size_t VTK_COMP_FIXED_WORDS = 3; // words before the per-block sizes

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

void byteswap_inplace(unsigned char* data, size_t element_size, size_t count)
{
    for (size_t i = 0; i < count; ++i)
        std::reverse(data + i * element_size, data + (i + 1) * element_size);
}

// Sequential reader over base64 text (whitespace is skipped).
class Base64Reader
{
  public:
    explicit Base64Reader(std::string_view text) : m_text(text)
    {
    }

    void read(unsigned char* dst, size_t n)
    {
        while (n > 0)
        {
            // Bytes left over from a partially consumed group first.
            if (m_buffered > 0)
            {
                const size_t take = std::min(n, m_buffered);
                std::memcpy(dst, m_buffer.data() + (3 - m_buffered), take);
                m_buffered -= take;
                dst += take;
                n -= take;
                continue;
            }
            // Fast path: the run of complete groups (no whitespace / padding) straight
            // into dst, in parallel for large arrays.
            if (n >= 3)
            {
                const size_t groups = std::min(n / 3, (m_text.size() - m_pos) / 4);
                const size_t done = decode_bulk(dst, groups);
                m_pos += 4 * done;
                dst += 3 * done;
                n -= 3 * done;
                if (n == 0)
                    break;
            }
            // Careful path for one group (whitespace, padding, the end of a segment).
            if (!decode_group())
                throw std::runtime_error("VTU base64 data ended unexpectedly.");
        }
    }

  private:
    static int value_of(char c)
    {
        if (c >= 'A' && c <= 'Z')
            return c - 'A';
        if (c >= 'a' && c <= 'z')
            return c - 'a' + 26;
        if (c >= '0' && c <= '9')
            return c - '0' + 52;
        if (c == '+' || c == '-')
            return 62;
        if (c == '/' || c == '_')
            return 63;
        return -1;
    }

    // 0..63 for base64 characters (standard and URL alphabet), -1 otherwise.
    static const std::array<int8_t, 256>& table()
    {
        static const std::array<int8_t, 256> t = [] {
            std::array<int8_t, 256> v{};
            for (int c = 0; c < 256; ++c)
                v[c] = static_cast<int8_t>(value_of(static_cast<char>(c)));
            return v;
        }();
        return t;
    }

    // Decodes complete groups starting at m_pos into dst until the first group that
    // contains whitespace or padding (at most `groups`). Returns the number decoded.
    size_t decode_bulk(unsigned char* dst, size_t groups) const
    {
        const auto& t = table();
        const unsigned char* src = reinterpret_cast<const unsigned char*>(m_text.data() + m_pos);
        std::atomic<size_t> first_invalid{groups};
        parallel::for_chunks(
            groups,
            [&](size_t begin, size_t end, size_t) {
                for (size_t g = begin; g < end; ++g)
                {
                    const unsigned char* in = src + 4 * g;
                    const int a = t[in[0]], b = t[in[1]], c = t[in[2]], d = t[in[3]];
                    if ((a | b | c | d) < 0)
                    {
                        size_t current = first_invalid.load();
                        while (g < current && !first_invalid.compare_exchange_weak(current, g))
                        {
                        }
                        return; // groups after this one in the chunk are decoded again later
                    }
                    const uint32_t v = (uint32_t(a) << 18) | (uint32_t(b) << 12) | (uint32_t(c) << 6) | uint32_t(d);
                    unsigned char* out = dst + 3 * g;
                    out[0] = static_cast<unsigned char>(v >> 16);
                    out[1] = static_cast<unsigned char>(v >> 8);
                    out[2] = static_cast<unsigned char>(v);
                }
            },
            1 << 16);
        return first_invalid.load();
    }

    // Decodes the next 4-character group into m_buffer (right-aligned).
    bool decode_group()
    {
        char group[4];
        size_t got = 0;
        while (got < 4 && m_pos < m_text.size())
        {
            const char c = m_text[m_pos++];
            if (!std::isspace(static_cast<unsigned char>(c)))
                group[got++] = c;
        }
        if (got == 0)
            return false;
        if (got < 2)
            throw std::runtime_error("Malformed base64 data in VTU file.");
        for (size_t i = got; i < 4; ++i)
            group[i] = '=';

        const int a = value_of(group[0]), b = value_of(group[1]);
        if (a < 0 || b < 0)
            throw std::runtime_error("Invalid base64 character in VTU file.");
        std::array<unsigned char, 3> out{};
        size_t count = 1;
        out[0] = static_cast<unsigned char>((a << 2) | (b >> 4));
        if (group[2] != '=')
        {
            const int c = value_of(group[2]);
            if (c < 0)
                throw std::runtime_error("Invalid base64 character in VTU file.");
            out[1] = static_cast<unsigned char>(((b & 0x0f) << 4) | (c >> 2));
            count = 2;
            if (group[3] != '=')
            {
                const int d = value_of(group[3]);
                if (d < 0)
                    throw std::runtime_error("Invalid base64 character in VTU file.");
                out[2] = static_cast<unsigned char>(((c & 0x03) << 6) | d);
                count = 3;
            }
        }
        // Right-align so read() can consume from (3 - m_buffered).
        std::memcpy(m_buffer.data() + (3 - count), out.data(), count);
        m_buffered = count;
        return true;
    }

    std::string_view m_text;
    size_t m_pos = 0;
    std::array<unsigned char, 3> m_buffer{};
    size_t m_buffered = 0;
};

// Sequential reader over raw bytes (appended data with encoding="raw").
class RawReader
{
  public:
    explicit RawReader(std::string_view bytes) : m_bytes(bytes)
    {
    }

    void read(unsigned char* dst, size_t n)
    {
        if (n > m_bytes.size() - m_pos)
            throw std::runtime_error("VTU raw appended data ended unexpectedly.");
        std::memcpy(dst, m_bytes.data() + m_pos, n);
        m_pos += n;
    }

  private:
    std::string_view m_bytes;
    size_t m_pos = 0;
};

template <typename Reader> uint64_t read_header_word(Reader& reader, const BinaryLayout& layout)
{
    unsigned char bytes[8] = {};
    reader.read(bytes, layout.header_bytes);
    if (layout.big_endian != host_is_big_endian())
        byteswap_inplace(bytes, layout.header_bytes, 1);
    if (layout.header_bytes == 4)
    {
        uint32_t v;
        std::memcpy(&v, bytes, 4);
        return v;
    }
    uint64_t v;
    std::memcpy(&v, bytes, 8);
    return v;
}

// Reads one binary DataArray (header + payload) and returns the decoded, uncompressed bytes.
template <typename Reader> std::vector<unsigned char> read_binary_block(Reader& reader, const BinaryLayout& layout)
{
    if (!layout.compressed)
    {
        const uint64_t size = read_header_word(reader, layout);
        std::vector<unsigned char> out(static_cast<size_t>(size));
        reader.read(out.data(), out.size());
        return out;
    }

    const uint64_t num_blocks = read_header_word(reader, layout);
    const uint64_t block_size = read_header_word(reader, layout);
    uint64_t last_size = read_header_word(reader, layout);
    if (num_blocks > 0 && last_size == 0)
        last_size = block_size; // VTK: 0 means the last block is full
    std::vector<uint64_t> compressed_sizes(static_cast<size_t>(num_blocks));
    for (auto& s : compressed_sizes)
        s = read_header_word(reader, layout);

    std::vector<unsigned char> out(num_blocks ? static_cast<size_t>((num_blocks - 1) * block_size + last_size) : 0);

    // Read all compressed blocks first (the reader is sequential), then inflate
    // the independent blocks in parallel.
    std::vector<size_t> starts(static_cast<size_t>(num_blocks) + 1, 0);
    for (uint64_t b = 0; b < num_blocks; ++b)
        starts[b + 1] = starts[b] + static_cast<size_t>(compressed_sizes[b]);
    std::vector<unsigned char> compressed(starts.back());
    reader.read(compressed.data(), compressed.size());

    parallel::for_each_index(
        static_cast<size_t>(num_blocks),
        [&](size_t b) {
            const uint64_t expected = (b + 1 == num_blocks) ? last_size : block_size;
            uLongf dest_len = static_cast<uLongf>(expected);
            if (uncompress(out.data() + b * block_size, &dest_len, compressed.data() + starts[b],
                           static_cast<uLong>(starts[b + 1] - starts[b])) != Z_OK ||
                dest_len != expected)
                throw std::runtime_error("ZLib decompression of VTU data failed.");
        },
        4); // a block is ~32 KB: a few blocks per thread are worth it
    return out;
}

std::string compress_and_encode(const unsigned char* data, size_t num_bytes, bool compress_data, size_t header_bytes)
{
    auto encode_words = [header_bytes](const std::vector<uint64_t>& words) {
        std::vector<unsigned char> bytes(words.size() * header_bytes);
        for (size_t i = 0; i < words.size(); ++i)
        {
            if (header_bytes == 4)
            {
                const uint32_t w = static_cast<uint32_t>(words[i]);
                std::memcpy(bytes.data() + i * 4, &w, 4);
            }
            else
                std::memcpy(bytes.data() + i * 8, &words[i], 8);
        }
        return bytes;
    };

    if (!compress_data)
    {
        std::vector<unsigned char> buffer = encode_words({num_bytes});
        buffer.insert(buffer.end(), data, data + num_bytes);
        return base64_encode(buffer.data(), buffer.size());
    }

    const size_t nb = num_bytes == 0 ? 0 : (num_bytes + VTK_BLOCK_SIZE - 1) / VTK_BLOCK_SIZE;
    std::vector<uint64_t> header(VTK_COMP_FIXED_WORDS + nb);
    header[0] = nb;
    header[1] = VTK_BLOCK_SIZE;
    header[2] = nb == 0 ? 0 : num_bytes - (nb - 1) * VTK_BLOCK_SIZE;

    std::string out;
    for (size_t b = 0; b < nb; ++b)
    {
        const size_t chunk = (b + 1 == nb) ? size_t(header[2]) : size_t{VTK_BLOCK_SIZE};
        uLongf comp_size = compressBound(static_cast<uLong>(chunk));
        std::vector<unsigned char> comp(comp_size);
        if (compress(comp.data(), &comp_size, data + b * VTK_BLOCK_SIZE, static_cast<uLong>(chunk)) != Z_OK)
            throw std::runtime_error("ZLib compression failed.");
        header[VTK_COMP_FIXED_WORDS + b] = comp_size;
        out += base64_encode(comp.data(), comp_size);
    }
    const std::vector<unsigned char> header_bytes_vec = encode_words(header);
    out.insert(0, base64_encode(header_bytes_vec.data(), header_bytes_vec.size()));
    return out;
}

// =============================================================================
// Data types
// =============================================================================

// Calls fn(std::type_identity<T>{}) with the C++ type of a VTU numeric type
// name. Returns false for non-numeric types (String, Bit, ...).
template <typename Fn> bool visit_vtu_type(std::string_view type, Fn&& fn)
{
    if (type == "Int8" || type == "Char")
        fn(std::type_identity<int8_t>{});
    else if (type == "UInt8")
        fn(std::type_identity<uint8_t>{});
    else if (type == "Int16")
        fn(std::type_identity<int16_t>{});
    else if (type == "UInt16")
        fn(std::type_identity<uint16_t>{});
    else if (type == "Int32")
        fn(std::type_identity<int32_t>{});
    else if (type == "UInt32")
        fn(std::type_identity<uint32_t>{});
    else if (type == "Int64")
        fn(std::type_identity<int64_t>{});
    else if (type == "UInt64")
        fn(std::type_identity<uint64_t>{});
    else if (type == "Float32")
        fn(std::type_identity<float>{});
    else if (type == "Float64")
        fn(std::type_identity<double>{});
    else
        return false;
    return true;
}

template <typename T> std::vector<T> bytes_to_vector(std::vector<unsigned char>& bytes, const BinaryLayout& layout)
{
    if (bytes.size() % sizeof(T) != 0)
        throw std::runtime_error("VTU data size is not a multiple of its element size.");
    const size_t count = bytes.size() / sizeof(T);
    if (layout.big_endian != host_is_big_endian() && sizeof(T) > 1)
        byteswap_inplace(bytes.data(), sizeof(T), count);
    std::vector<T> out(count);
    if (count)
        std::memcpy(out.data(), bytes.data(), bytes.size());
    return out;
}

// Parses whitespace separated ASCII values. Accepts nan / inf for floats.
template <typename T> std::vector<T> parse_ascii(std::string_view text)
{
    std::vector<T> out;
    size_t pos = 0;
    while (pos < text.size())
    {
        while (pos < text.size() && std::isspace(static_cast<unsigned char>(text[pos])))
            ++pos;
        if (pos >= text.size())
            break;
        size_t end = pos;
        while (end < text.size() && !std::isspace(static_cast<unsigned char>(text[end])))
            ++end;
        std::string_view token = text.substr(pos, end - pos);
        if (!token.empty() && token.front() == '+')
            token.remove_prefix(1);

        T value{};
        const auto [ptr, ec] = std::from_chars(token.data(), token.data() + token.size(), value);
        if (ec != std::errc{} || ptr != token.data() + token.size())
        {
            // Integer arrays occasionally contain values like "1.0e+00".
            double d = 0.0;
            const auto [dptr, dec] = std::from_chars(token.data(), token.data() + token.size(), d);
            if (!std::is_integral_v<T> || dec != std::errc{} || dptr != token.data() + token.size())
                throw std::runtime_error(std::format("Invalid ASCII value '{}' in VTU file.", token));
            value = static_cast<T>(d);
        }
        out.push_back(value);
        pos = end;
    }
    return out;
}

// Puts `values` into the variant, keeping the exact type when the variant has
// it, otherwise widening (integers -> int64, anything -> double).
template <typename VariantType, typename T> VariantType to_variant(std::vector<T>&& values)
{
    if constexpr (std::is_constructible_v<VariantType, std::vector<T>>)
        return VariantType{std::move(values)};
    else if constexpr (std::is_integral_v<T> && std::is_constructible_v<VariantType, std::vector<int64_t>>)
        return VariantType{std::vector<int64_t>(values.begin(), values.end())};
    else if constexpr (std::is_constructible_v<VariantType, std::vector<double>>)
        return VariantType{std::vector<double>(values.begin(), values.end())};
    else
        throw std::runtime_error("VTU data type cannot be stored in this array type.");
}

template <typename T> std::vector<T> cast_vector(const auto& values)
{
    return std::vector<T>(values.begin(), values.end());
}

// Everything needed to decode DataArrays of one file.
struct ReadContext
{
    BinaryLayout layout;
    std::string_view appended_base64; // after the '_' marker
    std::string_view appended_raw;    // after the '_' marker
};

std::string describe_array(pugi::xml_node array_node)
{
    return std::format("DataArray '{}' (type {}, format {})", array_node.attribute("Name").value(),
                       array_node.attribute("type").value(), array_node.attribute("format").value());
}

// Decodes a DataArray into VariantType. Throws for unsupported types / formats.
template <typename VariantType> VariantType read_array(pugi::xml_node array_node, const ReadContext& ctx)
{
    const std::string_view type = array_node.attribute("type").value();
    const std::string_view format = array_node.attribute("format").value();

    std::optional<VariantType> result;
    const bool numeric = visit_vtu_type(type, [&]<typename T>(std::type_identity<T>) {
        if (format == "ascii")
        {
            result = to_variant<VariantType>(parse_ascii<T>(array_node.child_value()));
            return;
        }

        std::vector<unsigned char> bytes;
        if (format == "binary")
        {
            Base64Reader reader(array_node.child_value());
            bytes = read_binary_block(reader, ctx.layout);
        }
        else if (format == "appended")
        {
            const size_t offset = array_node.attribute("offset").as_ullong();
            if (!ctx.appended_raw.empty())
            {
                if (offset > ctx.appended_raw.size())
                    throw std::runtime_error("Appended offset is out of bounds.");
                RawReader reader(ctx.appended_raw.substr(offset));
                bytes = read_binary_block(reader, ctx.layout);
            }
            else
            {
                if (offset > ctx.appended_base64.size())
                    throw std::runtime_error("Appended offset is out of bounds.");
                Base64Reader reader(ctx.appended_base64.substr(offset));
                bytes = read_binary_block(reader, ctx.layout);
            }
        }
        else
            throw std::runtime_error(std::format("Unsupported VTU DataArray format '{}'.", format));

        result = to_variant<VariantType>(bytes_to_vector<T>(bytes, ctx.layout));
    });

    if (!numeric)
        throw std::runtime_error(std::format("Unsupported VTU data type '{}'.", type));
    return std::move(*result);
}

// Reads an integer array (connectivity, offsets, types) as std::vector<T>.
template <typename T> std::vector<T> read_int_array(pugi::xml_node array_node, const ReadContext& ctx)
{
    using IntVariant =
        std::variant<std::vector<int8_t>, std::vector<uint8_t>, std::vector<int16_t>, std::vector<uint16_t>,
                     std::vector<int32_t>, std::vector<uint32_t>, std::vector<int64_t>, std::vector<uint64_t>>;
    const IntVariant v = read_array<IntVariant>(array_node, ctx);
    return std::visit([](const auto& values) { return cast_vector<T>(values); }, v);
}

// Concatenate variants into one flat array. All parts must hold the same
// alternative; used for merging per-piece / per-block data.
template <typename VariantType> VariantType concat_variants(const std::vector<const VariantType*>& parts)
{
    if (parts.empty())
        throw std::runtime_error("Cannot concatenate zero data arrays.");
    for (const auto* p : parts)
        if (p->index() != parts.front()->index())
            throw std::runtime_error("Cannot concatenate data arrays of different types.");

    return std::visit(
        [&parts](const auto& first) -> VariantType {
            using T = typename std::decay_t<decltype(first)>::value_type;
            std::vector<T> out;
            size_t total = 0;
            for (const auto* p : parts)
                total += std::get<std::vector<T>>(*p).size();
            out.reserve(total);
            for (const auto* p : parts)
            {
                const auto& v = std::get<std::vector<T>>(*p);
                out.insert(out.end(), v.begin(), v.end());
            }
            return VariantType{std::move(out)};
        },
        *parts.front());
}

// Human readable names of VTK cell types we do not support (for warnings).
std::string vtk_cell_type_name(uint8_t id)
{
    switch (id)
    {
    case 0:
        return "EMPTY_CELL";
    case 7:
        return "POLYGON";
    case 21:
        return "QUADRATIC_EDGE";
    case 22:
        return "QUADRATIC_TRIANGLE";
    case 23:
        return "QUADRATIC_QUAD";
    case 24:
        return "QUADRATIC_TETRA";
    case 25:
        return "QUADRATIC_HEXAHEDRON";
    case 26:
        return "QUADRATIC_WEDGE";
    case 27:
        return "QUADRATIC_PYRAMID";
    case 28:
        return "BIQUADRATIC_QUAD";
    case 29:
        return "TRIQUADRATIC_HEXAHEDRON";
    case 41:
        return "CONVEX_POINT_SET";
    case 42:
        return "POLYHEDRON";
    default:
        if (id >= 68 && id <= 75)
            return std::format("LAGRANGE ({})", id);
        if (id >= 76 && id <= 83)
            return std::format("BEZIER ({})", id);
        return std::format("type {}", id);
    }
}

// The file contents, prepared for pugixml. Raw appended data (binary bytes that
// are not valid XML) is cut out of the text before parsing and kept separately.
struct LoadedFile
{
    std::string xml;
    std::string raw_appended;
    bool has_raw_appended = false;
};

LoadedFile load_vtu_file(const std::string& path)
{
    std::ifstream in(path, std::ios::binary);
    if (!in)
        throw std::runtime_error(std::format("Cannot open file: {}", path));
    LoadedFile f;
    in.seekg(0, std::ios::end);
    f.xml.resize(static_cast<size_t>(in.tellg()));
    in.seekg(0, std::ios::beg);
    in.read(f.xml.data(), static_cast<std::streamsize>(f.xml.size()));

    const size_t tag = f.xml.find("<AppendedData");
    if (tag == std::string::npos)
        return f;
    const size_t tag_end = f.xml.find('>', tag);
    if (tag_end == std::string::npos)
        return f;
    const std::string_view tag_text = std::string_view(f.xml).substr(tag, tag_end - tag);
    if (tag_text.find("\"raw\"") == std::string_view::npos && tag_text.find("'raw'") == std::string_view::npos)
        return f; // base64: valid XML, handled by pugixml

    const size_t marker = f.xml.find('_', tag_end);
    const size_t close = f.xml.rfind("</AppendedData>");
    if (marker == std::string::npos || close == std::string::npos || close < marker)
        throw std::runtime_error("Malformed raw <AppendedData> section.");
    f.raw_appended = f.xml.substr(marker + 1, close - marker - 1);
    f.xml.erase(marker + 1, close - marker - 1);
    f.has_raw_appended = true;
    return f;
}

std::string_view get_appended_base64(const pugi::xml_document& doc)
{
    pugi::xml_node app_node = doc.child("VTKFile").child("AppendedData");
    if (!app_node)
        return {};
    std::string_view text = app_node.child_value();
    while (!text.empty() && std::isspace(static_cast<unsigned char>(text.front())))
        text.remove_prefix(1);
    if (!text.empty() && text.front() == '_')
        text.remove_prefix(1);
    return text;
}

} // namespace

// ========================================================================
// PUBLIC API: READ
// ========================================================================
DynamicMesh read_vtu(const std::string& path, const IOArgs& args)
{
    auto bool_arg = [&args](const char* key, bool fallback) {
        const auto it = args.find(key);
        return it == args.end() ? fallback : std::get<bool>(it->second);
    };
    const bool skip_unsupported_cells = bool_arg("skip_unsupported_cells", false);

    DynamicMesh mesh;
    LoadedFile file = load_vtu_file(path);
    pugi::xml_document doc;
    if (!doc.load_buffer(file.xml.data(), file.xml.size()))
        throw std::runtime_error(std::format("Failed to parse XML: {}", path));

    pugi::xml_node vtk_file_node = doc.child("VTKFile");
    if (std::string_view(vtk_file_node.attribute("type").value()) != "UnstructuredGrid")
        throw std::runtime_error(std::format("Not a VTU (UnstructuredGrid) file: {}", path));

    ReadContext ctx;
    const std::string_view header_type = vtk_file_node.attribute("header_type").value();
    if (header_type.empty() || header_type == "UInt32")
        ctx.layout.header_bytes = 4;
    else if (header_type == "UInt64")
        ctx.layout.header_bytes = 8;
    else
        throw std::runtime_error(std::format("Unsupported VTU header_type '{}'.", header_type));

    const std::string_view byte_order = vtk_file_node.attribute("byte_order").value();
    ctx.layout.big_endian = byte_order == "BigEndian";

    const std::string_view compressor = vtk_file_node.attribute("compressor").value();
    if (!compressor.empty() && compressor != "vtkZLibDataCompressor")
        throw std::runtime_error(std::format("Unsupported VTU compressor '{}' (only zlib is supported).", compressor));
    ctx.layout.compressed = !compressor.empty();

    if (file.has_raw_appended)
        ctx.appended_raw = file.raw_appended;
    else
        ctx.appended_base64 = get_appended_base64(doc);

    pugi::xml_node grid = vtk_file_node.child("UnstructuredGrid");
    if (!grid.child("Piece"))
        throw std::runtime_error("Invalid VTU format: missing Piece.");

    // Non-numeric arrays (String, ...) carry metadata we cannot represent: skip them.
    auto try_read_data = [&](pugi::xml_node arr) -> std::optional<DataVariant> {
        std::string_view type = arr.attribute("type").value();
        if (!visit_vtu_type(type, [](auto) {}))
        {
            io_log.warning("{}: skipping {} (unsupported data type).", path, describe_array(arr));
            return std::nullopt;
        }
        return read_array<DataVariant>(arr, ctx);
    };

    // ---- FieldData (mesh-global arrays) ----
    for (pugi::xml_node arr = grid.child("FieldData").child("DataArray"); arr; arr = arr.next_sibling("DataArray"))
    {
        auto data = try_read_data(arr);
        if (!data)
            continue;
        Field field;
        field.name = arr.attribute("Name").value();
        field.num_components = arr.attribute("NumberOfComponents").as_uint(1);
        field.data = std::move(*data);
        mesh.field_data[field.name] = std::move(field);
    }

    // A VTU file may contain multiple <Piece> entries. Each piece has its own
    // point array and its cells reference points with piece-local indices, so
    // we merge all pieces into one mesh while tracking a point offset and a
    // global cell-id base per piece.
    std::vector<CoordsVariant> point_parts;
    std::unordered_map<std::string, std::vector<DataVariant>> point_data_parts;
    std::unordered_map<std::string, size_t> point_data_comps;
    std::unordered_map<std::string, std::vector<DataVariant>> cell_data_parts;
    std::unordered_map<std::string, size_t> cell_data_comps;
    // Per block: the global cell ids (in merged order) that landed in it.
    std::vector<std::vector<int64_t>> block_cell_ids;
    // Skipped (unsupported) cells per VTK type id.
    std::map<uint8_t, size_t> skipped_cells;
    size_t empty_cells = 0;

    int64_t point_offset = 0;
    int64_t cell_base = 0;
    size_t piece_count = 0;

    for (pugi::xml_node piece = grid.child("Piece"); piece; piece = piece.next_sibling("Piece"))
    {
        ++piece_count;

        // ---- Points ----
        pugi::xml_node points_arr = piece.child("Points").child("DataArray");
        int64_t piece_points = 0;
        if (points_arr)
        {
            point_parts.push_back(read_array<CoordsVariant>(points_arr, ctx));
            piece_points =
                static_cast<int64_t>(std::visit([](const auto& v) { return v.size(); }, point_parts.back()) / 3);
        }
        else if (piece.attribute("NumberOfPoints").as_ullong() != 0)
            throw std::runtime_error("Invalid VTU format: Piece is missing its Points DataArray.");

        // ---- Cells ----
        std::vector<int64_t> flat_connectivity;
        std::vector<int64_t> flat_offsets;
        std::vector<uint8_t> flat_types;

        for (pugi::xml_node arr = piece.child("Cells").child("DataArray"); arr; arr = arr.next_sibling("DataArray"))
        {
            const std::string_view name = arr.attribute("Name").value();
            if (name == "types")
                flat_types = read_int_array<uint8_t>(arr, ctx);
            else if (name == "connectivity")
                flat_connectivity = read_int_array<int64_t>(arr, ctx);
            else if (name == "offsets")
                flat_offsets = read_int_array<int64_t>(arr, ctx);
            // "faces" / "faceoffsets" (polyhedra) are ignored: polyhedra are not supported.
        }
        if (flat_offsets.size() != flat_types.size())
            throw std::runtime_error("VTU cell 'offsets' and 'types' arrays differ in length.");

        // ---- Reconstruct CellBlocks ----
        auto get_block_index = [&](const ElementType& el_type) -> size_t {
            auto it = std::ranges::find(mesh.cell_blocks, el_type, &DynamicMesh::CellBlock::element_type);
            if (it == mesh.cell_blocks.end())
            {
                DynamicMesh::CellBlock new_block;
                new_block.name = el_type.get_friendly_name() + "_block";
                new_block.element_type = el_type;
                new_block.connectivity = std::vector<int64_t>{};
                mesh.cell_blocks.push_back(std::move(new_block));
                block_cell_ids.emplace_back();
                return mesh.cell_blocks.size() - 1;
            }
            return size_t(std::distance(mesh.cell_blocks.begin(), it));
        };

        auto node_at = [&](int64_t index) -> int64_t {
            if (index < 0 || size_t(index) >= flat_connectivity.size())
                throw std::runtime_error("VTU cell offsets exceed the connectivity array.");
            return flat_connectivity[size_t(index)] + point_offset;
        };

        struct DirectType
        {
            bool valid = false;
            size_t block = 0;
            int64_t num_nodes = 0;
            std::span<const int> permutation;
        };
        std::array<DirectType, 256> direct_types{};

        int64_t current_offset = 0;
        for (size_t i = 0; i < flat_types.size(); ++i)
        {
            const int64_t cell_end = flat_offsets[i];
            if (cell_end < current_offset)
                throw std::runtime_error("VTU cell offsets are not monotonically increasing.");
            const int64_t n_in = cell_end - current_offset;
            const int64_t global_cell_id = cell_base + static_cast<int64_t>(i);

            if (flat_types[i] == 0) // VTK_EMPTY_CELL: no nodes, nothing to keep
            {
                ++empty_cells;
                current_offset = cell_end;
                continue;
            }
            std::optional<VTK_ElementType> vtk_type = to_vtk_element_type(flat_types[i]);
            if (!vtk_type)
            {
                // Offsets tell us where the next cell starts, so skipping is safe.
                if (!skip_unsupported_cells)
                    throw std::runtime_error(
                        std::format("Unsupported VTK cell type: {} (cell {}). Pass skip_unsupported_cells=true "
                                    "to ignore such cells.",
                                    vtk_cell_type_name(flat_types[i]), global_cell_id));
                ++skipped_cells[flat_types[i]];
                current_offset = cell_end;
                continue;
            }

            if (is_direct_vtk_type(*vtk_type))
            {
                // Per VTK type: target block, node count and permutation (looked up once).
                DirectType& direct = direct_types[flat_types[i]];
                if (!direct.valid)
                {
                    const ElementType el_type = vtk_to_element(*vtk_type);
                    direct = {true, get_block_index(el_type), static_cast<int64_t>(el_type.num_linear_nodes),
                              get_vtk_permutation(*vtk_type)};
                }
                if (n_in != direct.num_nodes)
                    throw std::runtime_error(std::format("VTU cell {} (type {}) references {} nodes, expected {}.",
                                                         global_cell_id, flat_types[i], n_in, direct.num_nodes));
                if (cell_end > static_cast<int64_t>(flat_connectivity.size()))
                    throw std::runtime_error("VTU cell offsets exceed the connectivity array.");

                auto& conn_vec = std::get<std::vector<int64_t>>(mesh.cell_blocks[direct.block].connectivity);
                const int64_t* cell = flat_connectivity.data() + current_offset;
                for (int64_t n = 0; n < n_in; ++n)
                    conn_vec.push_back(cell[direct.permutation.empty() ? n : direct.permutation[n]] + point_offset);
                block_cell_ids[direct.block].push_back(global_cell_id);
            }
            else
            {
                // Compound types are decomposed into supported primitives.
                DecomposedCell decomp;
                if (*vtk_type == VTK_ElementType::POLYGON)
                {
                    decomp = decompose_polygon(static_cast<size_t>(n_in), [&](size_t k) {
                        const int64_t local = flat_connectivity.at(size_t(current_offset) + k);
                        return std::visit(
                            [&](const auto& pts) {
                                if (local < 0 || size_t(3 * local + 2) >= pts.size())
                                    throw std::runtime_error("VTU polygon references a node out of range.");
                                return std::array<double, 3>{double(pts[3 * local]), double(pts[3 * local + 1]),
                                                             double(pts[3 * local + 2])};
                            },
                            point_parts.back());
                    });
                }
                else
                    decomp = decompose_vtk_cell(*vtk_type, static_cast<size_t>(n_in));
                const size_t block_index = get_block_index(decomp.element);
                auto& conn_vec = std::get<std::vector<int64_t>>(mesh.cell_blocks[block_index].connectivity);
                for (const auto& child : decomp.children)
                {
                    for (int64_t idx : child)
                        conn_vec.push_back(node_at(current_offset + idx));
                    // Children inherit the parent cell's CellData value.
                    block_cell_ids[block_index].push_back(global_cell_id);
                }
            }
            current_offset = cell_end;
        }

        // ---- PointData ----
        for (pugi::xml_node arr = piece.child("PointData").child("DataArray"); arr; arr = arr.next_sibling("DataArray"))
        {
            std::string name = arr.attribute("Name").value();
            auto data = try_read_data(arr);
            if (!data)
                continue;
            size_t comps = arr.attribute("NumberOfComponents").as_uint(1);
            auto [it, inserted] = point_data_comps.try_emplace(name, comps);
            if (!inserted && it->second != comps)
                throw std::runtime_error(
                    std::format("PointData '{}' has inconsistent NumberOfComponents across pieces.", name));
            point_data_parts[name].push_back(std::move(*data));
        }

        // ---- CellData ----
        for (pugi::xml_node arr = piece.child("CellData").child("DataArray"); arr; arr = arr.next_sibling("DataArray"))
        {
            std::string name = arr.attribute("Name").value();
            auto data = try_read_data(arr);
            if (!data)
                continue;
            size_t comps = arr.attribute("NumberOfComponents").as_uint(1);
            auto [it, inserted] = cell_data_comps.try_emplace(name, comps);
            if (!inserted && it->second != comps)
                throw std::runtime_error(
                    std::format("CellData '{}' has inconsistent NumberOfComponents across pieces.", name));
            cell_data_parts[name].push_back(std::move(*data));
        }

        point_offset += piece_points;
        cell_base += static_cast<int64_t>(flat_types.size());
    }

    if (empty_cells > 0)
        io_log.info("{}: dropped {} empty cell(s) (VTK_EMPTY_CELL).", path, empty_cells);
    for (const auto& [type, count] : skipped_cells)
        io_log.warning("{}: skipped {} cell(s) of unsupported type {}.", path, count, vtk_cell_type_name(type));

    // ---- Merge the per-piece point arrays ----
    if (!point_parts.empty())
    {
        std::vector<const CoordsVariant*> parts;
        parts.reserve(point_parts.size());
        for (const auto& p : point_parts)
            parts.push_back(&p);
        mesh.points = concat_variants<CoordsVariant>(parts);
    }
    else
        mesh.points = std::vector<double>{};

    // ---- Merge PointData (a field must be present in every piece) ----
    for (const auto& [name, comps] : point_data_comps)
    {
        const auto& parts = point_data_parts.at(name);
        if (parts.size() != piece_count)
            throw std::runtime_error(std::format("PointData '{}' is missing in some pieces.", name));
        std::vector<const DataVariant*> ptrs;
        ptrs.reserve(parts.size());
        for (const auto& p : parts)
            ptrs.push_back(&p);

        Field field;
        field.name = name;
        field.num_components = comps;
        field.data = concat_variants<DataVariant>(ptrs);
        mesh.point_data[name] = std::move(field);
    }

    // ---- Slice the merged CellData into the blocks ----
    for (const auto& [name, comps] : cell_data_comps)
    {
        if (mesh.cell_blocks.empty())
            break;
        const auto& parts = cell_data_parts.at(name);
        if (parts.size() != piece_count)
            throw std::runtime_error(std::format("CellData '{}' is missing in some pieces.", name));
        std::vector<const DataVariant*> ptrs;
        ptrs.reserve(parts.size());
        for (const auto& p : parts)
            ptrs.push_back(&p);
        DataVariant data = concat_variants<DataVariant>(ptrs);

        const size_t k = comps;
        size_t b = 0;
        for (auto& block : mesh.cell_blocks)
        {
            Field slice;
            slice.name = name;
            slice.num_components = k;
            const auto& ids = block_cell_ids[b];
            slice.data = std::visit(
                [&ids, k, &name](const auto& vec) -> DataVariant {
                    using T = typename std::decay_t<decltype(vec)>::value_type;
                    std::vector<T> out;
                    out.reserve(ids.size() * k);
                    for (int64_t cell : ids)
                    {
                        if ((size_t(cell) + 1) * k > vec.size())
                            throw std::runtime_error(
                                std::format("CellData '{}' is shorter than the cell count.", name));
                        for (size_t c = 0; c < k; ++c)
                            out.push_back(vec[size_t(cell) * k + c]);
                    }
                    return DataVariant{std::move(out)};
                },
                data);
            block.cell_data[slice.name] = std::move(slice);
            ++b;
        }
    }

    // ---- Merge _real/_imag pairs back into complex fields if requested ----
    if (bool_arg("merge_complex", false))
        mesh.merge_complex();

    return mesh;
}

// ========================================================================
// PUBLIC API: WRITE
// ========================================================================
void write_vtu(const DynamicMesh& mesh, const std::string& path, const IOArgs& args)
{
    // Parse formatting arguments
    std::string format = "binary"; // Default format
    bool compress = false;         // Default to uncompressed

    if (args.count("format"))
        format = std::get<std::string>(args.at("format"));
    if (args.count("compress"))
        compress = std::get<bool>(args.at("compress"));

    bool is_appended = (format == "appended");
    bool is_binary = (format == "binary");
    bool is_ascii = (format == "ascii");

    if (!is_appended && !is_binary && !is_ascii)
        throw std::invalid_argument("Invalid VTU format: must be 'ascii', 'binary', or 'appended'");

    size_t header_bytes = 4;
    if (args.count("header_type"))
    {
        const std::string& ht = std::get<std::string>(args.at("header_type"));
        if (ht == "UInt64")
            header_bytes = 8;
        else if (ht != "UInt32")
            throw std::invalid_argument("Invalid VTU header_type: must be 'UInt32' or 'UInt64'");
    }

    bool use_pixel_voxel = false;
    if (args.count("use_pixel_voxel"))
        use_pixel_voxel = std::get<bool>(args.at("use_pixel_voxel"));

    pugi::xml_document doc;
    pugi::xml_node decl = doc.append_child(pugi::node_declaration);
    decl.append_attribute("version") = "1.0";

    pugi::xml_node vtk_file = doc.append_child("VTKFile");
    vtk_file.append_attribute("type") = "UnstructuredGrid";
    vtk_file.append_attribute("version") = "0.1";
    vtk_file.append_attribute("byte_order") = "LittleEndian";
    vtk_file.append_attribute("header_type") = header_bytes == 8 ? "UInt64" : "UInt32";

    // Compression only applies to binary and appended formats
    if (compress && (is_binary || is_appended))
        vtk_file.append_attribute("compressor") = "vtkZLibDataCompressor";

    pugi::xml_node grid_node = vtk_file.append_child("UnstructuredGrid");
    pugi::xml_node field_data_node; // created on demand, must precede <Piece>
    if (!mesh.field_data.empty())
        field_data_node = grid_node.append_child("FieldData");
    pugi::xml_node piece = grid_node.append_child("Piece");

    IndexVariant final_connectivity;
    std::vector<int64_t> offsets;
    std::vector<uint8_t> types;
    size_t num_cells = 0;
    int64_t current_offset = 0;

    if (!mesh.cell_blocks.empty())
    {
        std::visit(
            [&](const auto& first_conn) {
                using IndexType = typename std::decay_t<decltype(first_conn)>::value_type;
                std::vector<IndexType> flat_conn;

                for (const auto& block : mesh.cell_blocks)
                {
                    VTK_ElementType target_vtk_type = element_to_vtk(block.element_type, use_pixel_voxel);
                    int64_t nodes_per_cell = block.element_type.num_linear_nodes;

                    std::span<const int> permutation = get_vtk_permutation(target_vtk_type);

                    std::visit(
                        [&](const auto& vec) {
                            size_t block_cells = vec.size() / nodes_per_cell;
                            num_cells += block_cells;

                            for (size_t c = 0; c < block_cells; ++c)
                            {
                                for (int64_t n = 0; n < nodes_per_cell; ++n)
                                {
                                    int64_t write_idx = permutation.empty() ? n : permutation[n];
                                    flat_conn.push_back(static_cast<IndexType>(vec[c * nodes_per_cell + write_idx]));
                                }
                                current_offset += nodes_per_cell;
                                offsets.push_back(current_offset);
                                types.push_back(std::to_underlying(target_vtk_type));
                            }
                        },
                        block.connectivity);
                }
                final_connectivity = std::move(flat_conn);
            },
            mesh.cell_blocks[0].connectivity);
    }

    size_t num_points = std::visit([](const auto& vec) { return vec.size() / 3; }, mesh.points);
    piece.append_attribute("NumberOfPoints") = std::to_string(num_points).c_str();
    piece.append_attribute("NumberOfCells") = std::to_string(num_cells).c_str();

    // Appended mode accumulator
    std::string appended_payload = "_";
    size_t appended_offset = 0;

    auto append_data = [&](pugi::xml_node parent_node, const std::string& name, const auto& variant_data,
                           size_t comps) {
        // VTU stores data as one flat array of NumberOfComponents-wide tuples;
        // anything that does not fit that pattern (e.g. ragged data) is an error.
        const size_t flat_size = std::visit([](const auto& vec) { return vec.size(); }, variant_data);
        if (comps == 0 || flat_size % comps != 0)
            throw std::runtime_error(std::format(
                "DataArray '{}': data size {} is not divisible by NumberOfComponents {}.", name, flat_size, comps));

        auto arr = parent_node.append_child("DataArray");
        arr.append_attribute("Name") = name.c_str();
        arr.append_attribute("NumberOfComponents") = std::to_string(comps).c_str();
        arr.append_attribute("format") = format.c_str();

        std::visit(
            [&](const auto& vec) {
                using T = typename std::decay_t<decltype(vec)>::value_type;
                arr.append_attribute("type") = vtu_type_str<T>();

                if (is_binary || is_appended)
                {
                    const unsigned char* raw = reinterpret_cast<const unsigned char*>(vec.data());
                    size_t bytes = vec.size() * sizeof(T);
                    std::string b64 = compress_and_encode(raw, bytes, compress, header_bytes);

                    if (is_appended)
                    {
                        arr.append_attribute("offset") = std::to_string(appended_offset).c_str();
                        appended_payload += b64;
                        appended_offset += b64.size();
                    }
                    else // Inline Binary
                    {
                        arr.append_child(pugi::node_pcdata).set_value(("\n" + b64 + "\n").c_str());
                    }
                }
                else // ASCII
                {
                    std::stringstream ss;
                    if constexpr (std::is_floating_point_v<T>)
                        ss.precision(std::numeric_limits<T>::max_digits10);
                    for (const auto& val : vec)
                    {
                        if constexpr (std::is_same_v<T, uint8_t> || std::is_same_v<T, int8_t>)
                        {
                            ss << static_cast<int>(val) << " ";
                        }
                        else
                        {
                            ss << val << " ";
                        }
                    }
                    arr.append_child(pugi::node_pcdata).set_value(ss.str().c_str());
                }
            },
            variant_data);
    };

    // VTU has no complex type: complex fields are written as two separate
    // '<name>_real' / '<name>_imag' arrays (merge_complex() merges them back).
    auto append_field = [&](pugi::xml_node parent_node, const std::string& name, const Field& field) {
        if (const auto* complex_vec = std::get_if<std::vector<std::complex<double>>>(&field.data))
        {
            std::vector<double> re;
            std::vector<double> im;
            re.reserve(complex_vec->size());
            im.reserve(complex_vec->size());
            for (const auto& z : *complex_vec)
            {
                re.push_back(z.real());
                im.push_back(z.imag());
            }
            append_data(parent_node, name + "_real", DataVariant{std::move(re)}, field.num_components);
            append_data(parent_node, name + "_imag", DataVariant{std::move(im)}, field.num_components);
        }
        else
        {
            append_data(parent_node, name, field.data, field.num_components);
        }
    };

    for (const auto& [name, field] : mesh.field_data)
        append_field(field_data_node, name, field);

    pugi::xml_node points_node = piece.append_child("Points");
    append_data(points_node, "Points", mesh.points, 3);

    pugi::xml_node cells_node = piece.append_child("Cells");
    append_data(cells_node, "connectivity", final_connectivity, 1);
    append_data(cells_node, "offsets", IndexVariant{offsets}, 1);

    // std::vector<int32_t> types_i32(types.begin(), types.end());
    append_data(cells_node, "types", DataVariant{std::move(types)}, 1);

    if (!mesh.point_data.empty())
    {
        pugi::xml_node pt_data_node = piece.append_child("PointData");
        for (const auto& [name, field] : mesh.point_data)
        {
            append_field(pt_data_node, name, field);
        }
    }

    // Write CellData: a field is only written if EVERY block has it.
    // Order = block order x in-block cell order = exactly the connectivity order above.
    if (!mesh.cell_blocks.empty())
    {
        std::vector<std::string> common_fields;
        for (const auto& [name, field] : mesh.cell_blocks.front().cell_data)
        {
            if (std::ranges::all_of(mesh.cell_blocks, [&name](const auto& b) { return b.cell_data.count(name) > 0; }))
                common_fields.push_back(name);
        }

        if (!common_fields.empty())
        {
            pugi::xml_node cell_data_node = piece.append_child("CellData");
            for (const auto& name : common_fields)
            {
                const Field& first = mesh.cell_blocks.front().cell_data.at(name);
                std::vector<const DataVariant*> parts;
                parts.reserve(mesh.cell_blocks.size());
                for (const auto& block : mesh.cell_blocks)
                    parts.push_back(&block.cell_data.at(name).data);
                Field merged;
                merged.name = name;
                merged.num_components = first.num_components;
                merged.data = concat_variants(parts);
                append_field(cell_data_node, name, merged);
            }
        }
    }

    if (is_appended)
    {
        pugi::xml_node app_data_node = vtk_file.append_child("AppendedData");
        app_data_node.append_attribute("encoding") = "base64";
        app_data_node.append_child(pugi::node_pcdata).set_value(appended_payload.c_str());
    }

    if (!doc.save_file(path.c_str(), "  "))
        throw std::runtime_error(std::format("Failed to write XML: {}", path));
}

void register_format()
{
    FormatRegistry::readers()["vtu"] = read_vtu;
    FormatRegistry::writers()["vtu"] = write_vtu;
}

} // namespace mesh_tools::io::vtu

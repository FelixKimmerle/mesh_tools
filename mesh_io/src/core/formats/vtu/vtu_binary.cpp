#include "vtu_binary.hpp"

#include <base64.h>
#include <parallel/parallel.hpp>
#include <zlib.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace mesh_tools::io::vtu::detail
{

namespace
{

constexpr uint32_t VTK_BLOCK_SIZE = 32768; // vtkXMLWriter default
constexpr size_t VTK_COMP_FIXED_WORDS = 3; // words before the per-block sizes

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
                {
                    break;
                }
            }
            // Careful path for one group (whitespace, padding, the end of a segment).
            if (!decode_group())
            {
                throw std::runtime_error("VTU base64 data ended unexpectedly.");
            }
        }
    }

  private:
    static int value_of(char c)
    {
        if (c >= 'A' && c <= 'Z')
        {
            return c - 'A';
        }
        if (c >= 'a' && c <= 'z')
        {
            return c - 'a' + 26;
        }
        if (c >= '0' && c <= '9')
        {
            return c - '0' + 52;
        }
        if (c == '+' || c == '-')
        {
            return 62;
        }
        if (c == '/' || c == '_')
        {
            return 63;
        }
        return -1;
    }

    // 0..63 for base64 characters (standard and URL alphabet), -1 otherwise.
    static const std::array<int8_t, 256>& table()
    {
        static const std::array<int8_t, 256> t = [] {
            std::array<int8_t, 256> v{};
            for (int c = 0; c < 256; ++c)
            {
                v[c] = static_cast<int8_t>(value_of(static_cast<char>(c)));
            }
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
            {
                group[got++] = c;
            }
        }
        if (got == 0)
        {
            return false;
        }
        if (got < 2)
        {
            throw std::runtime_error("Malformed base64 data in VTU file.");
        }
        for (size_t i = got; i < 4; ++i)
        {
            group[i] = '=';
        }

        const int a = value_of(group[0]), b = value_of(group[1]);
        if (a < 0 || b < 0)
        {
            throw std::runtime_error("Invalid base64 character in VTU file.");
        }
        std::array<unsigned char, 3> out{};
        size_t count = 1;
        out[0] = static_cast<unsigned char>((a << 2) | (b >> 4));
        if (group[2] != '=')
        {
            const int c = value_of(group[2]);
            if (c < 0)
            {
                throw std::runtime_error("Invalid base64 character in VTU file.");
            }
            out[1] = static_cast<unsigned char>(((b & 0x0f) << 4) | (c >> 2));
            count = 2;
            if (group[3] != '=')
            {
                const int d = value_of(group[3]);
                if (d < 0)
                {
                    throw std::runtime_error("Invalid base64 character in VTU file.");
                }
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
        {
            throw std::runtime_error("VTU raw appended data ended unexpectedly.");
        }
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
    {
        byteswap_inplace(bytes, layout.header_bytes, 1);
    }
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
    {
        last_size = block_size; // VTK: 0 means the last block is full
    }
    if (num_blocks > 0 && last_size > block_size)
    {
        throw std::runtime_error("Corrupt VTU zlib header: last block size exceeds block size.");
    }
    std::vector<uint64_t> compressed_sizes(static_cast<size_t>(num_blocks));
    for (auto& s : compressed_sizes)
    {
        s = read_header_word(reader, layout);
    }

    size_t total_uncompressed = 0;
    if (num_blocks > 0)
    {
        if (block_size > 0 && (num_blocks - 1) > (std::numeric_limits<size_t>::max() - last_size) / block_size)
        {
            throw std::runtime_error("Corrupt VTU zlib header: uncompressed size overflow.");
        }
        total_uncompressed = static_cast<size_t>((num_blocks - 1) * block_size + last_size);
    }
    std::vector<unsigned char> out(total_uncompressed);

    // Read all compressed blocks first (the reader is sequential), then inflate
    // the independent blocks in parallel.
    std::vector<size_t> starts(static_cast<size_t>(num_blocks) + 1, 0);
    for (uint64_t b = 0; b < num_blocks; ++b)
    {
        if (compressed_sizes[b] > std::numeric_limits<size_t>::max() - starts[b])
        {
            throw std::runtime_error("Corrupt VTU zlib header: compressed size overflow.");
        }
        starts[b + 1] = starts[b] + static_cast<size_t>(compressed_sizes[b]);
    }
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
            {
                throw std::runtime_error("ZLib decompression of VTU data failed.");
            }
        },
        4); // a block is ~32 KB: a few blocks per thread are worth it
    return out;
}

} // namespace

void byteswap_inplace(unsigned char* data, size_t element_size, size_t count)
{
    for (size_t i = 0; i < count; ++i)
    {
        std::reverse(data + i * element_size, data + (i + 1) * element_size);
    }
}

std::vector<unsigned char> read_binary_base64(std::string_view base64, const BinaryLayout& layout)
{
    Base64Reader reader(base64);
    return read_binary_block(reader, layout);
}

std::vector<unsigned char> read_binary_raw(std::string_view bytes, const BinaryLayout& layout)
{
    RawReader reader(bytes);
    return read_binary_block(reader, layout);
}

std::string compress_and_encode(const unsigned char* data, size_t num_bytes, bool compress_data, size_t header_bytes)
{
    auto encode_words = [header_bytes](const std::vector<uint64_t>& words) {
        std::vector<unsigned char> bytes(words.size() * header_bytes);
        for (size_t i = 0; i < words.size(); ++i)
        {
            if (header_bytes == 4)
            {
                if (words[i] > std::numeric_limits<uint32_t>::max())
                {
                    throw std::runtime_error(
                        "VTU array exceeds 4 GiB UInt32 header limit; use header_type=\"UInt64\".");
                }
                const uint32_t w = static_cast<uint32_t>(words[i]);
                std::memcpy(bytes.data() + i * 4, &w, 4);
            }
            else
            {
                std::memcpy(bytes.data() + i * 8, &words[i], 8);
            }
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

    std::vector<std::vector<unsigned char>> blocks(nb);
    parallel::for_each_index(
        nb,
        [&](size_t b) {
            const size_t chunk = (b + 1 == nb) ? size_t(header[2]) : size_t{VTK_BLOCK_SIZE};
            uLongf comp_size = compressBound(static_cast<uLong>(chunk));
            blocks[b].resize(comp_size);
            if (compress(blocks[b].data(), &comp_size, data + b * VTK_BLOCK_SIZE, static_cast<uLong>(chunk)) != Z_OK)
            {
                throw std::runtime_error("ZLib compression failed.");
            }
            blocks[b].resize(comp_size);
            header[VTK_COMP_FIXED_WORDS + b] = comp_size;
        },
        4);

    size_t total_comp = 0;
    for (const auto& block : blocks)
    {
        total_comp += block.size();
    }

    // VTK and meshio decode the header as one base64 segment and the
    // concatenated compressed blocks as a single base64 segment after it.
    std::vector<unsigned char> compressed;
    compressed.reserve(total_comp);
    for (const auto& block : blocks)
    {
        compressed.insert(compressed.end(), block.begin(), block.end());
    }

    const std::vector<unsigned char> header_bytes_vec = encode_words(header);
    std::string out = base64_encode(header_bytes_vec.data(), header_bytes_vec.size());
    if (!compressed.empty())
    {
        out += base64_encode(compressed.data(), compressed.size());
    }
    return out;
}

} // namespace mesh_tools::io::vtu::detail

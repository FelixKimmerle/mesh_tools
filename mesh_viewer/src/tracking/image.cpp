#include "image.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>

// The copy ImGuiFileDialog brings along (mesh_viewer_build.hpp adds its directory).
#define STB_IMAGE_IMPLEMENTATION
#define STB_IMAGE_STATIC
#define STBI_ONLY_JPEG
#define STBI_ONLY_PNG
#define STBI_NO_STDIO
#define STBI_NO_LINEAR
#define STBI_NO_HDR
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#endif
#include "stb_image.h"
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

namespace mesh_tools::viewer::tracking
{

void Resampler::sample(const Image& image, const Eigen::Vector2f& center, float scale, float roll, float* out,
                       int width, int height, int stride, float gain, bool bgr)
{
    // 1. The part of the image that is needed, averaged over n x n pixels.
    const int n = std::max(1, static_cast<int>(std::lround(scale)));
    const float c = std::cos(roll) * scale, s = std::sin(roll) * scale;
    const float reach_x = 0.5f * (std::abs(c) * float(width) + std::abs(s) * float(height)) + float(2 * n);
    const float reach_y = 0.5f * (std::abs(s) * float(width) + std::abs(c) * float(height)) + float(2 * n);
    const auto cell = [n](float v) { return static_cast<int>(std::floor(v / float(n))); };
    const int cells_x = std::max(1, image.width / n), cells_y = std::max(1, image.height / n);
    const int x0 = std::clamp(cell(center.x() - reach_x), 0, cells_x - 1);
    const int y0 = std::clamp(cell(center.y() - reach_y), 0, cells_y - 1);
    const int x1 = std::clamp(cell(center.x() + reach_x), x0, cells_x - 1);
    const int y1 = std::clamp(cell(center.y() + reach_y), y0, cells_y - 1);
    const int w = x1 - x0 + 1, h = y1 - y0 + 1;
    m_reduced.assign(static_cast<size_t>(w) * static_cast<size_t>(h) * 3, 0);
    if (n == 1)
    {
        for (int y = 0; y < h; ++y)
        {
            const uint8_t* src = image.pixel(x0, y0 + y);
            std::transform(src, src + 3 * w, &m_reduced[static_cast<size_t>(y) * static_cast<size_t>(w) * 3],
                           [](uint8_t v) { return static_cast<uint16_t>(v * 64); });
        }
    }
    else
    {
        std::vector<uint32_t> sums(static_cast<size_t>(w) * 3);
        const uint32_t area = static_cast<uint32_t>(n * n);
        for (int y = 0; y < h; ++y)
        {
            std::fill(sums.begin(), sums.end(), 0u);
            for (int k = 0; k < n; ++k)
            {
                const uint8_t* src = image.pixel(x0 * n, (y0 + y) * n + k);
                for (int x = 0; x < w; ++x)
                {
                    uint32_t r = 0, g = 0, b = 0;
                    for (int i = 0; i < n; ++i, src += 3)
                    {
                        r += src[0];
                        g += src[1];
                        b += src[2];
                    }
                    sums[static_cast<size_t>(3 * x)] += r;
                    sums[static_cast<size_t>(3 * x + 1)] += g;
                    sums[static_cast<size_t>(3 * x + 2)] += b;
                }
            }
            std::transform(sums.begin(), sums.end(), &m_reduced[static_cast<size_t>(y) * static_cast<size_t>(w) * 3],
                           [area](uint32_t v) { return static_cast<uint16_t>((v * 64 + area / 2) / area); });
        }
    }

    // 2. Bilinear samples of it. Positions in cells, relative to the center of the first cell.
    const float inv = 1.0f / float(n);
    const float ox = center.x() * inv - float(x0) - 0.5f, oy = center.y() * inv - float(y0) - 0.5f;
    const float unit = gain / 64.0f;
    for (int y = 0; y < height; ++y)
    {
        for (int x = 0; x < width; ++x, out += stride)
        {
            const float dx = float(x) + 0.5f - 0.5f * float(width), dy = float(y) + 0.5f - 0.5f * float(height);
            const float sx = std::clamp(ox + (c * dx - s * dy) * inv, 0.0f, float(w - 1));
            const float sy = std::clamp(oy + (s * dx + c * dy) * inv, 0.0f, float(h - 1));
            const int ix = std::min(static_cast<int>(sx), std::max(w - 2, 0));
            const int iy = std::min(static_cast<int>(sy), std::max(h - 2, 0));
            const float fx = sx - float(ix), fy = sy - float(iy);
            const uint16_t* a = &m_reduced[(static_cast<size_t>(iy) * static_cast<size_t>(w) + size_t(ix)) * 3];
            const uint16_t* b = h > 1 ? a + 3 * w : a;
            const int right = w > 1 ? 3 : 0;
            const float w00 = (1 - fx) * (1 - fy) * unit, w10 = fx * (1 - fy) * unit;
            const float w01 = (1 - fx) * fy * unit, w11 = fx * fy * unit;
            for (int i = 0; i < 3; ++i)
            {
                const float v =
                    w00 * float(a[i]) + w10 * float(a[i + right]) + w01 * float(b[i]) + w11 * float(b[i + right]);
                out[bgr ? 2 - i : i] = v;
            }
        }
    }
}

namespace
{

// The Huffman tables of the JPEG standard (K.3 - K.6), as one DHT segment: motion JPEG streams use
// them without storing them.
std::vector<uint8_t> standard_huffman_tables()
{
    static constexpr uint8_t dc_counts[2][16] = {{0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0},
                                                 {0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0}};
    static constexpr uint8_t ac_counts[2][16] = {{0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d},
                                                 {0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77}};
    static constexpr uint8_t ac_luminance[162] = {
        0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07, 0x22, 0x71,
        0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0, 0x24, 0x33, 0x62, 0x72,
        0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x34, 0x35, 0x36, 0x37,
        0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59,
        0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83,
        0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3,
        0xa4, 0xa5, 0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
        0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
        0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8, 0xf9, 0xfa};
    static constexpr uint8_t ac_chrominance[162] = {
        0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71, 0x13, 0x22,
        0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0, 0x15, 0x62, 0x72, 0xd1,
        0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x35, 0x36,
        0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58,
        0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a,
        0x82, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a,
        0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba,
        0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
        0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8, 0xf9, 0xfa};
    std::vector<uint8_t> out{0xff, 0xc4, 0, 0};
    for (uint8_t t = 0; t < 2; ++t)
    {
        out.push_back(t); // DC table t
        out.insert(out.end(), dc_counts[t], dc_counts[t] + 16);
        for (uint8_t v = 0; v < 12; ++v)
        {
            out.push_back(v);
        }
        out.push_back(uint8_t(0x10 | t)); // AC table t
        out.insert(out.end(), ac_counts[t], ac_counts[t] + 16);
        const uint8_t* values = t == 0 ? ac_luminance : ac_chrominance;
        out.insert(out.end(), values, values + 162);
    }
    const size_t length = out.size() - 2;
    out[2] = static_cast<uint8_t>(length >> 8);
    out[3] = static_cast<uint8_t>(length & 0xff);
    return out;
}

// Where the standard Huffman tables have to go: the start of the scan of a JPEG without tables; 0 if
// it has its own (or is no JPEG).
size_t missing_huffman_tables(std::span<const uint8_t> data)
{
    if (data.size() < 4 || data[0] != 0xff || data[1] != 0xd8)
    {
        return 0;
    }
    size_t i = 2;
    while (i + 4 <= data.size() && data[i] == 0xff)
    {
        const uint8_t marker = data[i + 1];
        if (marker == 0xc4)
        {
            return 0;
        }
        if (marker == 0xda)
        {
            return i;
        }
        i += marker == 0xff ? 1 : 2 + (size_t(data[i + 2]) << 8 | data[i + 3]);
    }
    return 0;
}

} // namespace

bool decode_image(std::span<const uint8_t> data, Image& out)
{
    std::vector<uint8_t> completed;
    if (const size_t at = missing_huffman_tables(data))
    {
        static const std::vector<uint8_t> tables = standard_huffman_tables();
        completed.reserve(data.size() + tables.size());
        completed.assign(data.begin(), data.begin() + std::ptrdiff_t(at));
        completed.insert(completed.end(), tables.begin(), tables.end());
        completed.insert(completed.end(), data.begin() + std::ptrdiff_t(at), data.end());
        data = completed;
    }
    int w = 0, h = 0, channels = 0;
    const std::unique_ptr<stbi_uc, void (*)(void*)> pixels(
        stbi_load_from_memory(data.data(), static_cast<int>(data.size()), &w, &h, &channels, 3), &stbi_image_free);
    if (!pixels)
    {
        return false;
    }
    out.resize(w, h);
    std::memcpy(out.rgb.data(), pixels.get(), out.rgb.size());
    return true;
}

void rotate_image(const Image& in, int quarter_turns, Image& out)
{
    const int turns = ((quarter_turns % 4) + 4) % 4;
    turns % 2 == 0 ? out.resize(in.width, in.height) : out.resize(in.height, in.width);
    for (int y = 0; y < in.height; ++y)
    {
        const uint8_t* src = in.pixel(0, y);
        for (int x = 0; x < in.width; ++x, src += 3)
        {
            uint8_t* dst = turns == 0   ? out.pixel(x, y)
                           : turns == 1 ? out.pixel(in.height - 1 - y, x)
                           : turns == 2 ? out.pixel(in.width - 1 - x, in.height - 1 - y)
                                        : out.pixel(y, in.width - 1 - x);
            dst[0] = src[0];
            dst[1] = src[1];
            dst[2] = src[2];
        }
    }
}

void shrink_image(const Image& in, int max_width, Image& out)
{
    const int n = std::max(1, (in.width + max_width - 1) / max_width);
    out.resize(in.width / n, in.height / n);
    const int area = n * n;
    for (int y = 0; y < out.height; ++y)
    {
        for (int x = 0; x < out.width; ++x)
        {
            int sum[3] = {};
            for (int k = 0; k < n; ++k)
            {
                const uint8_t* s = in.pixel(x * n, y * n + k);
                for (int i = 0; i < n; ++i, s += 3)
                {
                    sum[0] += s[0];
                    sum[1] += s[1];
                    sum[2] += s[2];
                }
            }
            uint8_t* d = out.pixel(x, y);
            for (int c = 0; c < 3; ++c)
            {
                d[c] = static_cast<uint8_t>(sum[c] / area);
            }
        }
    }
}

} // namespace mesh_tools::viewer::tracking

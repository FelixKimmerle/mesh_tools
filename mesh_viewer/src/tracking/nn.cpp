#include "nn.hpp"

#include <algorithm>
#include <bit>
#include <cstring>
#include <stdexcept>

#if defined(__x86_64__) || defined(_M_X64)
#define MESH_VIEWER_NN_X86 1
#include <immintrin.h>
#if defined(_MSC_VER)
#include <intrin.h>
#else
#include <cpuid.h>
#endif
#else
#define MESH_VIEWER_NN_X86 0
#endif

namespace mesh_tools::viewer::tracking::nn
{

// The inner loops for one instruction set (see nn_kernels.inl).
struct Kernels
{
    const char* name;
    int width; // floats per vector
    void (*conv)(int rows, const float* const* in, int depth, const float* weights, const float* bias,
                 float* const* out, int channels);
    void (*depthwise)(const float* const* in, int step, const float* weights, const float* bias, float* out, int width,
                      int channels);
    void (*prelu)(float* x, long long pixels, const float* slope, int channels);
    void (*relu)(float* x, long long count);
    void (*add)(const float* a, const float* b, float* out, long long count);
    void (*max_pool)(const float* a, const float* b, float* out, int width, int channels);
};

namespace baseline
{
#include "nn_kernels.inl"

#if MESH_VIEWER_NN_X86
struct Vector // SSE2, part of x86-64
{
    using Reg = __m128;
    static constexpr int width = 4;
    static Reg load(const float* p)
    {
        return _mm_load_ps(p);
    }
    static Reg broadcast(const float* p)
    {
        return _mm_set1_ps(*p);
    }
    static Reg zero()
    {
        return _mm_setzero_ps();
    }
    static void store(float* p, Reg a)
    {
        _mm_store_ps(p, a);
    }
    static Reg multiply_add(Reg sum, Reg a, Reg b)
    {
        return _mm_add_ps(sum, _mm_mul_ps(a, b));
    }
    static Reg add(Reg a, Reg b)
    {
        return _mm_add_ps(a, b);
    }
    static Reg max(Reg a, Reg b)
    {
        return _mm_max_ps(a, b);
    }
    static Reg min(Reg a, Reg b)
    {
        return _mm_min_ps(a, b);
    }
};
constexpr const char* name = "SSE2";
#else
struct Vector // other CPUs: loops of 4 the compiler can vectorize
{
    struct Reg
    {
        float v[4];
    };
    static constexpr int width = 4;
    template <class F> static Reg each(F f)
    {
        return {{f(0), f(1), f(2), f(3)}};
    }
    static Reg load(const float* p)
    {
        return each([&](int i) { return p[i]; });
    }
    static Reg broadcast(const float* p)
    {
        return each([&](int) { return *p; });
    }
    static Reg zero()
    {
        return each([](int) { return 0.0f; });
    }
    static void store(float* p, Reg a)
    {
        std::memcpy(p, a.v, sizeof(a.v));
    }
    static Reg multiply_add(Reg sum, Reg a, Reg b)
    {
        return each([&](int i) { return sum.v[i] + a.v[i] * b.v[i]; });
    }
    static Reg add(Reg a, Reg b)
    {
        return each([&](int i) { return a.v[i] + b.v[i]; });
    }
    static Reg max(Reg a, Reg b)
    {
        return each([&](int i) { return a.v[i] > b.v[i] ? a.v[i] : b.v[i]; });
    }
    static Reg min(Reg a, Reg b)
    {
        return each([&](int i) { return a.v[i] < b.v[i] ? a.v[i] : b.v[i]; });
    }
};
constexpr const char* name = "generic";
#endif

constexpr Kernels kernels{name,
                          Vector::width,
                          conv<Vector>,
                          depthwise<Vector>,
                          prelu<Vector>,
                          relu<Vector>,
                          nn::baseline::add<Vector>,
                          max_pool<Vector>};
} // namespace baseline

#if MESH_VIEWER_NN_X86
// Only this part may use AVX2 / FMA (MSVC allows the intrinsics everywhere).
#if defined(__clang__)
#pragma clang attribute push(__attribute__((target("avx2,fma"))), apply_to = function)
#elif defined(__GNUC__)
#pragma GCC push_options
#pragma GCC target("avx2,fma")
#endif
namespace avx2
{
#include "nn_kernels.inl"

struct Vector
{
    using Reg = __m256;
    static constexpr int width = 8;
    static Reg load(const float* p)
    {
        return _mm256_load_ps(p);
    }
    static Reg broadcast(const float* p)
    {
        return _mm256_broadcast_ss(p);
    }
    static Reg zero()
    {
        return _mm256_setzero_ps();
    }
    static void store(float* p, Reg a)
    {
        _mm256_store_ps(p, a);
    }
    static Reg multiply_add(Reg sum, Reg a, Reg b)
    {
        return _mm256_fmadd_ps(a, b, sum);
    }
    static Reg add(Reg a, Reg b)
    {
        return _mm256_add_ps(a, b);
    }
    static Reg max(Reg a, Reg b)
    {
        return _mm256_max_ps(a, b);
    }
    static Reg min(Reg a, Reg b)
    {
        return _mm256_min_ps(a, b);
    }
};

constexpr Kernels kernels{"AVX2",        Vector::width, conv<Vector>,      depthwise<Vector>,
                          prelu<Vector>, relu<Vector>,  avx2::add<Vector>, max_pool<Vector>};
} // namespace avx2
#if defined(__clang__)
#pragma clang attribute pop
#elif defined(__GNUC__)
#pragma GCC pop_options
#endif
#endif

namespace
{

constexpr int max_rows = 6; // output pixels the convolution kernel computes at once

int round_up(int value, int multiple)
{
    return (value + multiple - 1) / multiple * multiple;
}

#if MESH_VIEWER_NN_X86
#if !defined(_MSC_VER) || defined(__clang__)
__attribute__((target("xsave")))
#endif
uint64_t enabled_vector_state()
{
    return _xgetbv(0);
}

// AVX2 and FMA, by the CPU and with the operating system saving the registers.
bool cpu_has_avx2()
{
    uint32_t r1[4] = {}, r7[4] = {}; // eax, ebx, ecx, edx
#if defined(_MSC_VER)
    __cpuidex(reinterpret_cast<int*>(r1), 0, 0);
    if (r1[0] < 7)
    {
        return false;
    }
    __cpuidex(reinterpret_cast<int*>(r1), 1, 0);
    __cpuidex(reinterpret_cast<int*>(r7), 7, 0);
#else
    if (!__get_cpuid_count(7, 0, &r7[0], &r7[1], &r7[2], &r7[3]) || !__get_cpuid(1, &r1[0], &r1[1], &r1[2], &r1[3]))
    {
        return false;
    }
#endif
    const bool fma = r1[2] & (1u << 12), osxsave = r1[2] & (1u << 27), avx = r1[2] & (1u << 28);
    const bool avx2 = r7[1] & (1u << 5);
    return fma && osxsave && avx && avx2 && (enabled_vector_state() & 6) == 6;
}
#endif

const Kernels& select_kernels(Simd simd)
{
#if MESH_VIEWER_NN_X86
    static const bool has_avx2 = cpu_has_avx2();
    if (simd == Simd::Best && has_avx2)
    {
        return avx2::kernels;
    }
#endif
    (void)simd;
    return baseline::kernels;
}

} // namespace

float half_to_float(uint16_t half)
{
    const uint32_t sign = uint32_t(half & 0x8000) << 16;
    const uint32_t exponent = (half >> 10) & 0x1f;
    const uint32_t mantissa = half & 0x3ff;
    if (exponent == 0) // zero and subnormal numbers
    {
        const float value = static_cast<float>(mantissa) * 0x1p-24f;
        return sign ? -value : value;
    }
    const uint32_t e = exponent == 31 ? 255 : exponent + 112;
    return std::bit_cast<float>(sign | (e << 23) | (mantissa << 13));
}

void AlignedFloats::resize(size_t size)
{
    constexpr size_t align = 8;
    if (size > m_capacity)
    {
        m_storage = std::make_unique<float[]>(size + align);
        const auto address = reinterpret_cast<uintptr_t>(m_storage.get());
        m_data =
            m_storage.get() + ((align * sizeof(float) - address % (align * sizeof(float))) / sizeof(float)) % align;
        m_capacity = size;
    }
    m_size = size;
}

void Tensor::reshape(int h, int w, int c)
{
    height = h;
    width = w;
    channels = c;
    stride = round_up(c, 8);
    values.resize(static_cast<size_t>(h) * static_cast<size_t>(w) * static_cast<size_t>(stride));
}

Network::Network(int input_channels, int slots, std::vector<Op> ops, std::vector<int32_t> outputs,
                 std::span<const uint16_t> weights, Simd simd)
    : m_input_channels(input_channels), m_kernels(&select_kernels(simd)), m_outputs(std::move(outputs)),
      m_slots(static_cast<size_t>(slots))
{
    const auto valid_slot = [&](int32_t s) { return s >= 0 && s < slots; };
    m_layers.reserve(ops.size());
    for (const Op& op : ops)
    {
        const size_t cin = static_cast<size_t>(op.channels_in), cout = static_cast<size_t>(op.channels_out);
        const size_t k2 = static_cast<size_t>(op.kernel) * static_cast<size_t>(op.kernel);
        const size_t bias_at = op.kind == OpKind::Conv ? cout * k2 * cin : op.kind == OpKind::Depthwise ? k2 * cin : 0;
        const size_t count = op.kind == OpKind::Conv || op.kind == OpKind::Depthwise ? bias_at + cout
                             : op.kind == OpKind::PRelu                              ? cin
                                                                                     : 0;
        if (!valid_slot(op.in0) || !valid_slot(op.out) || (op.kind == OpKind::Add && !valid_slot(op.in1)) ||
            op.weights < 0 || static_cast<size_t>(op.weights) + count > weights.size() ||
            (op.kind == OpKind::Depthwise && op.kernel != 3))
        {
            throw std::runtime_error("face tracking: invalid model data");
        }
        Layer& layer = m_layers.emplace_back();
        layer.op = op;
        const auto w = weights.subspan(static_cast<size_t>(op.weights), count);
        const auto fill = [](AlignedFloats& a, size_t size) {
            a.resize(size);
            std::fill_n(a.data(), size, 0.0f);
        };
        const size_t cout8 = static_cast<size_t>(round_up(op.channels_out, 8));
        if (op.kind == OpKind::Conv)
        {
            // tiles of two vectors of output channels (the last one may be one vector)
            const size_t tile = 2 * static_cast<size_t>(m_kernels->width);
            const size_t depth = k2 * cin;
            fill(layer.weights, depth * cout8);
            for (size_t o = 0; o < cout; ++o)
            {
                const size_t start = o / tile * tile, size = std::min(tile, cout8 - start);
                for (size_t d = 0; d < depth; ++d)
                {
                    layer.weights.data()[start * depth + d * size + (o - start)] = half_to_float(w[o * depth + d]);
                }
            }
        }
        else if (op.kind == OpKind::Depthwise)
        {
            fill(layer.weights, k2 * cout8);
            for (size_t i = 0; i < k2 * cout; ++i)
            {
                layer.weights.data()[i / cout * cout8 + i % cout] = half_to_float(w[i]);
            }
        }
        if (count > 0)
        {
            fill(layer.bias, cout8); // PRelu: the slopes
            for (size_t i = 0; i + bias_at < count; ++i)
            {
                layer.bias.data()[i] = half_to_float(w[bias_at + i]);
            }
        }
    }
}

Network::~Network() = default;
Network::Network(Network&&) noexcept = default;
Network& Network::operator=(Network&&) noexcept = default;

const char* Network::simd_name() const
{
    return m_kernels->name;
}

const Tensor& Network::padded(const Tensor& in, const Op& op)
{
    if (op.pad_begin == 0 && op.pad_end == 0)
    {
        return in;
    }
    const int border = op.pad_begin + op.pad_end;
    m_padded.reshape(in.height + border, in.width + border, in.channels);
    const size_t row = static_cast<size_t>(m_padded.width) * static_cast<size_t>(m_padded.stride);
    const size_t left = static_cast<size_t>(op.pad_begin) * static_cast<size_t>(in.stride);
    const size_t inner = static_cast<size_t>(in.width) * static_cast<size_t>(in.stride);
    for (int y = 0; y < m_padded.height; ++y)
    {
        float* out = m_padded.pixel(y, 0);
        const int from = y - op.pad_begin;
        if (from < 0 || from >= in.height)
        {
            std::fill_n(out, row, 0.0f);
            continue;
        }
        std::fill_n(out, left, 0.0f);
        std::copy_n(in.pixel(from, 0), inner, out + left);
        std::fill_n(out + left + inner, row - left - inner, 0.0f);
    }
    return m_padded;
}

void Network::run()
{
    const Kernels& kernels = *m_kernels;
    for (const Layer& layer : m_layers)
    {
        const Op& op = layer.op;
        const Tensor& in = m_slots[static_cast<size_t>(op.in0)];
        Tensor& out = m_slots[static_cast<size_t>(op.out)];
        if (in.channels != op.channels_in)
        {
            throw std::logic_error("face tracking: tensor shapes do not match");
        }
        const long long values = static_cast<long long>(in.values.size());
        switch (op.kind)
        {
        case OpKind::Conv: {
            const Tensor& src = padded(in, op);
            const int k = op.kernel;
            out.reshape((src.height - k) / op.stride + 1, (src.width - k) / op.stride + 1, op.channels_out);
            const int depth = k * k * op.channels_in;
            m_rows.resize(static_cast<size_t>(k > 1 ? max_rows * depth : 0));
            const float* inputs[max_rows];
            float* outputs[max_rows];
            for (int y = 0; y < out.height; ++y)
            {
                for (int x = 0; x < out.width; x += max_rows)
                {
                    const int rows = std::min(max_rows, out.width - x);
                    for (int r = 0; r < rows; ++r)
                    {
                        const int sx = (x + r) * op.stride;
                        outputs[r] = out.pixel(y, x + r);
                        inputs[r] = src.pixel(y * op.stride, sx);
                        if (k > 1)
                        {
                            float* gathered = m_rows.data() + r * depth;
                            inputs[r] = gathered;
                            for (int ky = 0; ky < k; ++ky)
                            {
                                for (int kx = 0; kx < k; ++kx)
                                {
                                    gathered =
                                        std::copy_n(src.pixel(y * op.stride + ky, sx + kx), op.channels_in, gathered);
                                }
                            }
                        }
                    }
                    kernels.conv(rows, inputs, depth, layer.weights.data(), layer.bias.data(), outputs, out.stride);
                }
            }
            break;
        }
        case OpKind::Depthwise: {
            const Tensor& src = padded(in, op);
            out.reshape((src.height - 3) / op.stride + 1, (src.width - 3) / op.stride + 1, op.channels_out);
            for (int y = 0; y < out.height; ++y)
            {
                const int sy = y * op.stride;
                const float* rows[3] = {src.pixel(sy, 0), src.pixel(sy + 1, 0), src.pixel(sy + 2, 0)};
                kernels.depthwise(rows, op.stride * src.stride, layer.weights.data(), layer.bias.data(),
                                  out.pixel(y, 0), out.width, out.stride);
            }
            break;
        }
        case OpKind::PRelu:
            if (&out != &in)
            {
                out.reshape(in.height, in.width, in.channels);
                std::copy_n(in.values.data(), in.values.size(), out.values.data());
            }
            kernels.prelu(out.values.data(), values / in.stride, layer.bias.data(), out.stride);
            break;
        case OpKind::Relu:
            if (&out != &in)
            {
                out.reshape(in.height, in.width, in.channels);
                std::copy_n(in.values.data(), in.values.size(), out.values.data());
            }
            kernels.relu(out.values.data(), values);
            break;
        case OpKind::Add: {
            const Tensor& other = m_slots[static_cast<size_t>(op.in1)];
            if (other.values.size() != in.values.size())
            {
                throw std::logic_error("face tracking: tensor shapes do not match");
            }
            out.reshape(in.height, in.width, in.channels);
            kernels.add(in.values.data(), other.values.data(), out.values.data(), values);
            break;
        }
        case OpKind::MaxPool:
            out.reshape(in.height / 2, in.width / 2, in.channels);
            for (int y = 0; y < out.height; ++y)
            {
                kernels.max_pool(in.pixel(2 * y, 0), in.pixel(2 * y + 1, 0), out.pixel(y, 0), out.width, out.stride);
            }
            break;
        case OpKind::Upsample:
            out.reshape(in.height * 2, in.width * 2, in.channels);
            for (int y = 0; y < out.height; ++y)
            {
                for (int x = 0; x < out.width; ++x)
                {
                    std::copy_n(in.pixel(y / 2, x / 2), in.stride, out.pixel(y, x));
                }
            }
            break;
        case OpKind::Pad:
            out.reshape(in.height, in.width, op.channels_out);
            for (int y = 0; y < out.height; ++y)
            {
                for (int x = 0; x < out.width; ++x)
                {
                    float* o = std::copy_n(in.pixel(y, x), in.channels, out.pixel(y, x));
                    std::fill_n(o, out.stride - in.channels, 0.0f);
                }
            }
            break;
        }
    }
}

} // namespace mesh_tools::viewer::tracking::nn

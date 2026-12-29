#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

namespace mesh_tools::viewer::tracking::nn
{

// A minimal runner for the small convolutional networks of the face tracking: the eight
// operations they consist of, on the CPU, single-threaded. Plain SSE2 (every x86-64 CPU), or
// AVX2 + FMA when the CPU has them (checked at run time).

// Float allocation aligned for the widest vectors.
class AlignedFloats
{
  public:
    void resize(size_t size); // the content is undefined afterwards
    float* data()
    {
        return m_data;
    }
    const float* data() const
    {
        return m_data;
    }
    size_t size() const
    {
        return m_size;
    }

  private:
    std::unique_ptr<float[]> m_storage;
    float* m_data = nullptr;
    size_t m_size = 0;
    size_t m_capacity = 0;
};

// Image-shaped tensor: height x width x channels, every pixel padded to a multiple of 8 floats
// (`stride`), so the kernels only ever work on whole vectors.
struct Tensor
{
    int height = 0;
    int width = 0;
    int channels = 0;
    int stride = 0;
    AlignedFloats values;

    void reshape(int h, int w, int c);
    float* pixel(int y, int x)
    {
        return values.data() + (static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x)) *
                                   static_cast<size_t>(stride);
    }
    const float* pixel(int y, int x) const
    {
        return const_cast<Tensor*>(this)->pixel(y, x);
    }
};

enum class OpKind : int32_t
{
    Conv,      // any kernel, all input channels
    Depthwise, // 3x3, one filter per channel
    PRelu,     // slope per channel
    Relu,
    Add,
    MaxPool,  // 2x2
    Upsample, // 2x, nearest
    Pad,      // more channels, filled with zeros
};

// One operation; the first 11 fields as stored in the model file.
struct Op
{
    OpKind kind = OpKind::Conv;
    int32_t in0 = 0;
    int32_t in1 = -1;
    int32_t out = 0;
    int32_t kernel = 1;
    int32_t stride = 1;
    int32_t pad_begin = 0;
    int32_t pad_end = 0;
    int32_t channels_in = 0;
    int32_t channels_out = 0;
    int32_t weights = 0; // offset in the file's weights
};

enum class Simd
{
    Best, // what the CPU supports
    Sse2, // the baseline (tests, comparisons)
};

struct Kernels; // the inner loops for one instruction set (nn.cpp)

// A network, ready to run. Not thread-safe: run() works in the object's own buffers.
class Network
{
  public:
    // `weights`: of the whole model file, as half floats.
    Network(int input_channels, int slots, std::vector<Op> ops, std::vector<int32_t> outputs,
            std::span<const uint16_t> weights, Simd simd = Simd::Best);
    ~Network();
    Network(Network&&) noexcept;
    Network& operator=(Network&&) noexcept;

    // Fill the input (reshape() it first: any size the network's strides divide), then run().
    Tensor& input()
    {
        return m_slots[0];
    }
    int input_channels() const
    {
        return m_input_channels;
    }
    void run();
    // Valid until the next run().
    const Tensor& output(size_t i) const
    {
        return m_slots[static_cast<size_t>(m_outputs[i])];
    }
    size_t output_count() const
    {
        return m_outputs.size();
    }
    const char* simd_name() const;

  private:
    struct Layer
    {
        Op op;
        AlignedFloats weights; // packed for the kernels
        AlignedFloats bias;
    };
    const Tensor& padded(const Tensor& in, const Op& op);

    int m_input_channels = 0;
    const Kernels* m_kernels = nullptr;
    std::vector<Layer> m_layers;
    std::vector<int32_t> m_outputs;
    std::vector<Tensor> m_slots;
    Tensor m_padded;      // an input with its border
    AlignedFloats m_rows; // the inputs of a few output pixels, gathered (kernels larger than 1x1)
};

float half_to_float(uint16_t half);

} // namespace mesh_tools::viewer::tracking::nn

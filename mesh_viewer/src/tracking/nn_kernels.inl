// The inner loops, written once for any vector type `V` (nn.cpp includes this file once per
// instruction set, with the compiler told which instructions it may use). Nothing from the
// standard library in here: a function instantiated with AVX2 must not end up in the baseline code.

// `rows` output pixels x `vectors` vectors of output channels: bias + weights * input, the
// innermost kernel of the convolutions.
template <class V, int rows, int vectors>
static void conv_tile(const float* const* in, int depth, const float* weights, const float* bias, float* const* out)
{
    typename V::Reg acc[rows][vectors];
    for (int r = 0; r < rows; ++r)
    {
        for (int v = 0; v < vectors; ++v)
        {
            acc[r][v] = V::load(bias + v * V::width);
        }
    }
    for (int k = 0; k < depth; ++k)
    {
        for (int r = 0; r < rows; ++r)
        {
            const typename V::Reg x = V::broadcast(in[r] + k);
            for (int v = 0; v < vectors; ++v)
            {
                acc[r][v] = V::multiply_add(acc[r][v], x, V::load(weights + v * V::width));
            }
        }
        weights += vectors * V::width;
    }
    for (int r = 0; r < rows; ++r)
    {
        for (int v = 0; v < vectors; ++v)
        {
            V::store(out[r] + v * V::width, acc[r][v]);
        }
    }
}

// Up to 6 output pixels, all output channels. Weights: tiles of two vectors of output channels
// (the last one may be a single vector), depth x tile.
template <class V, int rows>
static void conv_rows(const float* const* in, int depth, const float* weights, const float* bias, float* const* out,
                      int channels)
{
    float* o[rows];
    int c = 0;
    for (; c + 2 * V::width <= channels; c += 2 * V::width)
    {
        for (int r = 0; r < rows; ++r)
        {
            o[r] = out[r] + c;
        }
        conv_tile<V, rows, 2>(in, depth, weights, bias + c, o);
        weights += static_cast<long long>(depth) * 2 * V::width;
    }
    if (c < channels)
    {
        for (int r = 0; r < rows; ++r)
        {
            o[r] = out[r] + c;
        }
        conv_tile<V, rows, 1>(in, depth, weights, bias + c, o);
    }
}

template <class V>
static void conv(int rows, const float* const* in, int depth, const float* weights, const float* bias,
                 float* const* out, int channels)
{
    switch (rows)
    {
    case 6:
        return conv_rows<V, 6>(in, depth, weights, bias, out, channels);
    case 5:
        return conv_rows<V, 5>(in, depth, weights, bias, out, channels);
    case 4:
        return conv_rows<V, 4>(in, depth, weights, bias, out, channels);
    case 3:
        return conv_rows<V, 3>(in, depth, weights, bias, out, channels);
    case 2:
        return conv_rows<V, 2>(in, depth, weights, bias, out, channels);
    default:
        return conv_rows<V, 1>(in, depth, weights, bias, out, channels);
    }
}

// One output row of a 3x3 depthwise convolution. `in`: the three input rows; `step`: floats between
// the inputs of neighboring output pixels; weights: 9 x channels.
template <class V>
static void depthwise(const float* const* in, int step, const float* weights, const float* bias, float* out, int width,
                      int channels)
{
    const float* a = in[0];
    const float* b = in[1];
    const float* c = in[2];
    for (int x = 0; x < width; ++x)
    {
        for (int i = 0; i < channels; i += V::width)
        {
            const float* w = weights + i;
            typename V::Reg s = V::load(bias + i);
            s = V::multiply_add(s, V::load(a + i), V::load(w));
            s = V::multiply_add(s, V::load(a + i + channels), V::load(w + channels));
            s = V::multiply_add(s, V::load(a + i + 2 * channels), V::load(w + 2 * channels));
            s = V::multiply_add(s, V::load(b + i), V::load(w + 3 * channels));
            s = V::multiply_add(s, V::load(b + i + channels), V::load(w + 4 * channels));
            s = V::multiply_add(s, V::load(b + i + 2 * channels), V::load(w + 5 * channels));
            s = V::multiply_add(s, V::load(c + i), V::load(w + 6 * channels));
            s = V::multiply_add(s, V::load(c + i + channels), V::load(w + 7 * channels));
            s = V::multiply_add(s, V::load(c + i + 2 * channels), V::load(w + 8 * channels));
            V::store(out + i, s);
        }
        a += step;
        b += step;
        c += step;
        out += channels;
    }
}

template <class V> static void prelu(float* x, long long pixels, const float* slope, int channels)
{
    const typename V::Reg zero = V::zero();
    for (long long p = 0; p < pixels; ++p, x += channels)
    {
        for (int i = 0; i < channels; i += V::width)
        {
            const typename V::Reg v = V::load(x + i);
            V::store(x + i, V::multiply_add(V::max(v, zero), V::min(v, zero), V::load(slope + i)));
        }
    }
}

template <class V> static void relu(float* x, long long count)
{
    const typename V::Reg zero = V::zero();
    for (long long i = 0; i < count; i += V::width)
    {
        V::store(x + i, V::max(V::load(x + i), zero));
    }
}

template <class V> static void add(const float* a, const float* b, float* out, long long count)
{
    for (long long i = 0; i < count; i += V::width)
    {
        V::store(out + i, V::add(V::load(a + i), V::load(b + i)));
    }
}

// One output row of a 2x2 max pooling.
template <class V> static void max_pool(const float* a, const float* b, float* out, int width, int channels)
{
    for (int x = 0; x < width; ++x, a += 2 * channels, b += 2 * channels, out += channels)
    {
        for (int i = 0; i < channels; i += V::width)
        {
            V::store(out + i, V::max(V::max(V::load(a + i), V::load(a + i + channels)),
                                     V::max(V::load(b + i), V::load(b + i + channels))));
        }
    }
}

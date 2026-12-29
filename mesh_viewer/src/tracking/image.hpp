#pragma once

#include <Eigen/Dense>

#include <cstdint>
#include <span>
#include <vector>

namespace mesh_tools::viewer::tracking
{

// An 8 bit RGB image, rows from the top, no padding.
struct Image
{
    int width = 0;
    int height = 0;
    std::vector<uint8_t> rgb;

    void resize(int w, int h)
    {
        width = w;
        height = h;
        rgb.resize(static_cast<size_t>(w) * static_cast<size_t>(h) * 3);
    }
    bool empty() const
    {
        return rgb.empty();
    }
    const uint8_t* pixel(int x, int y) const
    {
        return &rgb[(static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x)) * 3];
    }
    uint8_t* pixel(int x, int y)
    {
        return &rgb[(static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x)) * 3];
    }
};

// A square, possibly turned part of an image (pixels; 0 is the left / top edge of the first pixel).
struct Region
{
    Eigen::Vector2f center = Eigen::Vector2f::Zero();
    float size = 0.0f; // edge length
    float roll = 0.0f; // radians, clockwise in the image (y down)
};

// Scales image regions to network inputs: averaged when shrinking (no aliasing), bilinear, the
// border pixels repeated outside of the image. Keeps its scratch memory.
class Resampler
{
  public:
    // Output pixel (x, y) shows the image at center + R(roll) * scale * ((x, y) + 0.5 - out / 2).
    // `out`: height x width pixels, `stride` floats apart, the first three set to the color * gain.
    void sample(const Image& image, const Eigen::Vector2f& center, float scale, float roll, float* out, int width,
                int height, int stride, float gain, bool bgr);

  private:
    std::vector<uint16_t> m_reduced; // the source part, averaged over n x n pixels, times 64
};

// Decodes a JPEG (also the MJPEG frames of webcams, which often leave out the Huffman tables) or a
// PNG. False if the data is broken.
bool decode_image(std::span<const uint8_t> data, Image& out);

// Turns the image by a multiple of 90 degrees (a camera mounted sideways): clockwise.
void rotate_image(const Image& in, int quarter_turns, Image& out);

// Averages n x n pixels so that the result is at most `max_width` wide.
void shrink_image(const Image& in, int max_width, Image& out);

} // namespace mesh_tools::viewer::tracking

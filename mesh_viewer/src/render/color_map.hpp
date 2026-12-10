#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

using Rgb = std::array<float, 3>;

// A color map (transfer function from a normalized scalar t in [0, 1] to a
// color), defined by control points that are interpolated linearly in RGB.
// Values outside the range are clamped; NaN maps to `nan_color`.
//
// Adding a color map: append a preset in color_map.cpp. Everything else (the
// GPU lookup table, the UI combos, the legend) picks it up automatically.
// Non-linear interpolation (e.g. in Lab / Msh space) can be baked into more
// control points, as done for "Cool to Warm".
struct ColorMap
{
    struct ControlPoint
    {
        float x; // position in [0, 1], ascending
        Rgb color;
    };

    std::string name;
    std::vector<ControlPoint> points;
    Rgb nan_color = {1.0f, 1.0f, 0.0f};

    Rgb sample(float t) const;
    // `n` evenly spaced samples from t = 0 to t = 1 as RGBA8.
    std::vector<std::array<uint8_t, 4>> bake(size_t n) const;
};

// Built-in color maps; index 0 is the default ("Cool to Warm", like ParaView).
std::span<const ColorMap> color_map_presets();
// Index of the cyclic preset (phases: -pi and pi get the same color).
size_t cyclic_color_map();

} // namespace mesh_tools::viewer

#include "color_map.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace mesh_tools::viewer
{

Rgb ColorMap::sample(float t) const
{
    if (points.empty())
    {
        return {1.0f, 1.0f, 1.0f};
    }
    if (std::isnan(t))
    {
        return nan_color;
    }
    if (t <= points.front().x)
    {
        return points.front().color;
    }
    if (t >= points.back().x)
    {
        return points.back().color;
    }
    const auto hi =
        std::upper_bound(points.begin(), points.end(), t, [](float v, const ControlPoint& p) { return v < p.x; });
    const auto lo = hi - 1;
    const float f = hi->x > lo->x ? (t - lo->x) / (hi->x - lo->x) : 0.0f;
    Rgb c;
    for (int i = 0; i < 3; ++i)
    {
        c[i] = lo->color[i] + f * (hi->color[i] - lo->color[i]);
    }
    return c;
}

std::vector<std::array<uint8_t, 4>> ColorMap::bake(size_t n) const
{
    std::vector<std::array<uint8_t, 4>> texels(n);
    for (size_t i = 0; i < n; ++i)
    {
        const Rgb c = sample(n > 1 ? float(i) / float(n - 1) : 0.0f);
        for (int k = 0; k < 3; ++k)
        {
            texels[i][k] = static_cast<uint8_t>(std::lround(std::clamp(c[k], 0.0f, 1.0f) * 255.0f));
        }
        texels[i][3] = 255;
    }
    return texels;
}

namespace
{

constexpr Rgb hex(uint32_t v)
{
    return {float((v >> 16) & 0xff) / 255.0f, float((v >> 8) & 0xff) / 255.0f, float(v & 0xff) / 255.0f};
}

// Evenly spaced colors -> control points.
std::vector<ColorMap::ControlPoint> even(std::initializer_list<Rgb> colors)
{
    std::vector<ColorMap::ControlPoint> pts;
    const size_t n = colors.size();
    size_t i = 0;
    for (const Rgb& c : colors)
    {
        pts.push_back({n > 1 ? float(i++) / float(n - 1) : 0.0f, c});
    }
    return pts;
}

std::vector<ColorMap> make_presets()
{
    std::vector<ColorMap> maps;

    // Moreland's diverging map (ParaView's default), sampled in Msh space.
    maps.push_back({"Cool to Warm",
                    {{0.0000f, {0.231f, 0.298f, 0.753f}},
                     {0.0625f, {0.305f, 0.406f, 0.844f}},
                     {0.1250f, {0.384f, 0.509f, 0.917f}},
                     {0.1875f, {0.467f, 0.604f, 0.968f}},
                     {0.2500f, {0.553f, 0.689f, 0.995f}},
                     {0.3125f, {0.639f, 0.759f, 0.998f}},
                     {0.3750f, {0.722f, 0.814f, 0.976f}},
                     {0.4375f, {0.799f, 0.850f, 0.932f}},
                     {0.5000f, {0.865f, 0.865f, 0.865f}},
                     {0.5625f, {0.924f, 0.827f, 0.775f}},
                     {0.6250f, {0.959f, 0.770f, 0.678f}},
                     {0.6875f, {0.970f, 0.695f, 0.579f}},
                     {0.7500f, {0.958f, 0.603f, 0.482f}},
                     {0.8125f, {0.924f, 0.498f, 0.388f}},
                     {0.8750f, {0.870f, 0.379f, 0.300f}},
                     {0.9375f, {0.796f, 0.242f, 0.220f}},
                     {1.0000f, {0.706f, 0.016f, 0.149f}}},
                    {1.0f, 1.0f, 0.0f}});

    maps.push_back({"Viridis",
                    even({hex(0x440154), hex(0x482475), hex(0x414487), hex(0x355F8D), hex(0x2A788E), hex(0x21918C),
                          hex(0x22A884), hex(0x44BF70), hex(0x7AD151), hex(0xBDDF26), hex(0xFDE725)}),
                    {1.0f, 0.0f, 0.0f}});

    maps.push_back({"Inferno",
                    even({hex(0x000004), hex(0x160B39), hex(0x420A68), hex(0x6A176E), hex(0x932667), hex(0xBC3754),
                          hex(0xDD513A), hex(0xF37819), hex(0xFCA50A), hex(0xF6D746), hex(0xFCFFA4)}),
                    {0.0f, 1.0f, 0.0f}});

    maps.push_back(
        {"Blue to Red Rainbow",
         even({{0.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 1.0f}, {0.0f, 1.0f, 0.0f}, {1.0f, 1.0f, 0.0f}, {1.0f, 0.0f, 0.0f}}),
         {0.5f, 0.5f, 0.5f}});

    maps.push_back({"Jet",
                    {{0.0f, {0.0f, 0.0f, 0.5f}},
                     {0.125f, {0.0f, 0.0f, 1.0f}},
                     {0.375f, {0.0f, 1.0f, 1.0f}},
                     {0.625f, {1.0f, 1.0f, 0.0f}},
                     {0.875f, {1.0f, 0.0f, 0.0f}},
                     {1.0f, {0.5f, 0.0f, 0.0f}}},
                    {0.5f, 0.5f, 0.5f}});

    maps.push_back({"Grayscale", even({{0.0f, 0.0f, 0.0f}, {1.0f, 1.0f, 1.0f}}), {1.0f, 0.0f, 0.0f}});

    // Cyclic (like matplotlib's "twilight"): both ends the same light gray, so angles of -pi and
    // pi get one color. For phases.
    maps.push_back({"Twilight (cyclic)",
                    even({hex(0xE2D9E2), hex(0x9DACCB), hex(0x6181BF), hex(0x5A46A6), hex(0x3B1F55),
                          hex(0x6B1E45), hex(0xA34A3F), hex(0xC88E7C), hex(0xE2D9E2)}),
                    {0.0f, 1.0f, 0.0f}});
    return maps;
}

} // namespace

size_t cyclic_color_map()
{
    return color_map_presets().size() - 1;
}

std::span<const ColorMap> color_map_presets()
{
    static const std::vector<ColorMap> presets = make_presets();
    return presets;
}

} // namespace mesh_tools::viewer

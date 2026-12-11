#pragma once

#include "core/filters/glyphs.hpp"
#include "field_values.hpp"
#include "render/gpu_glyphs.hpp"
#include "selection.hpp"

#include <Eigen/Dense>

#include <array>
#include <memory>
#include <string>

namespace mesh_tools::viewer
{

// Display settings of a glyph set. Changing them needs no re-run of the filter.
struct GlyphStyle
{
    enum class Length
    {
        Magnitude, // proportional to |v|; the longest glyph is `size` x the glyph spacing
        Uniform,   // all `size` x the glyph spacing (direction only)
    };
    Length length = Length::Magnitude;
    float size = 1.0f;      // relative to the automatic size (glyph spacing)
    // Magnitude drawn `size` x the glyph spacing long (Length::Magnitude). 0: the longest glyph's.
    // A fixed value gives several glyph sets one scale (e.g. real and imaginary parts).
    float reference = 0.0f;
    float thickness = 1.0f; // relative to the automatic shaft radius

    bool color_by_magnitude = true;
    size_t color_map = 0; // index into color_map_presets()
    ValueRange range;     // magnitudes mapped to the ends of the color map
    bool fixed_range = false; // keep `range` when the glyphs are made again (else: their magnitudes)
    bool show_legend = true;  // a color legend of the magnitude (color_by_magnitude)
    // On a time series (or an animated complex field): the length scale (reference 0) and the
    // color range come from the largest / smallest |v| of all steps, not of the step shown, so a
    // vector that grows linearly also looks like it (GlyphObject::series_range).
    bool series_scale = true;
    std::array<float, 4> color = {0.92f, 0.92f, 0.92f, 1.0f};
};

// A glyph set in the scene (the output of a Glyphs filter).
struct GlyphObject
{
    ObjectId id = 0;
    std::string name;
    bool visible = true;
    ObjectId producer = 0; // filter that made it
    uint64_t version = 1;  // bumped when the data is replaced (downstream filters re-run)

    std::shared_ptr<const proc::GlyphSet> data;
    Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
    std::unique_ptr<GpuGlyphs> gpu;
    GlyphStyle style;

    // |v| over the whole time series of the input (GlyphStyle::series_scale): exact over all phases
    // for animated complex fields; for a series read from a file it grows with every step shown
    // (complete after one pass). Invalid without a time series. Reset when the parameters, the
    // input or its series change (series_key).
    ValueRange series_range;
    bool series_range_exact = false;
    uint64_t series_key = 0;

    // The magnitude drawn one glyph spacing long (style.size 1) when style.reference is 0.
    float auto_reference() const
    {
        if (style.series_scale && series_range.valid())
        {
            return static_cast<float>(series_range.max);
        }
        return data ? data->max_magnitude : 0.0f;
    }

    // Automatic magnitude color range: the time-series range when series_scale is active,
    // else the current glyph set's [min_magnitude, max_magnitude].
    ValueRange auto_range() const
    {
        if (style.series_scale && series_range.valid())
        {
            return series_range;
        }
        ValueRange r;
        if (data)
        {
            r.add(data->min_magnitude);
            r.add(data->max_magnitude);
        }
        return r;
    }
};

} // namespace mesh_tools::viewer

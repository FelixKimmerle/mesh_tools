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
};

} // namespace mesh_tools::viewer

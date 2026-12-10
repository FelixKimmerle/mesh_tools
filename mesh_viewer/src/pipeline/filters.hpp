#pragma once

#include "core/filters/glyphs.hpp"
#include "filter.hpp"

#include <memory>
#include <optional>
#include <string>

// The filter implementations, one file each (<name>_filter.cpp). They are
// created through filter_types() (filter_registry.cpp).
namespace mesh_tools::viewer
{

// Gradient of a point data scalar -> 3D vector array on a copy of the mesh.
std::unique_ptr<Filter> make_gradient_filter();
// Arrows for a vector array, thinned out evenly -> glyph set.
std::unique_ptr<Filter> make_glyph_filter();

// The parameters of a Glyphs filter, for setting it up without its UI (Python).
struct GlyphParameters
{
    std::string field; // vector array (2 or 3 components)
    double phase = 0.0; // complex arrays: Re(u exp(i phase)) (0: real part, -pi/2: imaginary part)
    proc::FieldLocation location = proc::FieldLocation::Point;
    bool surface_only = true; // point data: only the outer surface's nodes
    proc::GlyphThinning thinning = proc::GlyphThinning::Even;
    int max_glyphs = 20000; // Even: about this many
    int stride = 10;        // Stride: every n-th
};
// nullopt: `filter` is not a Glyphs filter.
std::optional<GlyphParameters> glyph_parameters(const Filter& filter);
// False: `filter` is not a Glyphs filter. Bump the node's params_version to re-run it.
bool set_glyph_parameters(Filter& filter, const GlyphParameters& parameters);

} // namespace mesh_tools::viewer

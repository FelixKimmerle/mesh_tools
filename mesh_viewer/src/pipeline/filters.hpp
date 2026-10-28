#pragma once

#include "filter.hpp"

#include <memory>

// The filter implementations, one file each (<name>_filter.cpp). They are
// created through filter_types() (filter_registry.cpp).
namespace mesh_tools::viewer
{

// Gradient of a point data scalar -> 3D vector array on a copy of the mesh.
std::unique_ptr<Filter> make_gradient_filter();
// Arrows for a vector array, thinned out evenly -> glyph set.
std::unique_ptr<Filter> make_glyph_filter();

} // namespace mesh_tools::viewer

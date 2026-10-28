#pragma once

#include "core/mesh_types.hpp"
#include "core/progress.hpp"

#include <string>

namespace mesh_tools::proc
{

// Where a derived field is stored.
enum class FieldLocation
{
    Point,
    Cell,
};

struct GradientOptions
{
    std::string field; // point data array (input)
    int component = 0; // component of a multi-component array; magnitude_component: the magnitude
    FieldLocation output = FieldLocation::Point;
    std::string output_name; // empty: "grad(<field>)"
};

// Gradient of a point data scalar, added to `mesh` as a 3-component Float64 array.
//
// Per cell, the linear function through its (linear) nodes is fitted in the
// least squares sense: exact for simplices (P1 gradient), a good approximation
// for quads / hexes / wedges / pyramids. Lower dimensional cells (triangles in
// 3D, lines) get the minimum norm solution, i.e. the in-plane gradient.
// Point output averages the gradients of the cells around each node.
// Returns the name of the new array. Throws if the input array does not exist.
std::string add_gradient(Mesh64& mesh, const GradientOptions& options, const ProgressFn& progress = {});

} // namespace mesh_tools::proc

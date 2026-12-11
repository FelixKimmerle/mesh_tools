#pragma once

#include "core/mesh_types.hpp"
#include "core/progress.hpp"
#include "gradient.hpp" // FieldLocation

#include <string>

namespace mesh_tools::proc
{

// Vector calculus & field-processing filters on Mesh64.

struct VectorCalculusOptions
{
    std::string field; // 2- or 3-component point data array (curl requires 3)
    double phase = 0.0; // complex arrays: differentiate Re(u exp(i phase))
    FieldLocation output = FieldLocation::Point;
    std::string output_name; // empty: "curl(<field>)" or "div(<field>)"
};

// Curl (rot) of a 3-component point vector field -> 3-component Float64 array.
std::string add_curl(Mesh64& mesh, const VectorCalculusOptions& options, const ProgressFn& progress = {});

// Divergence of a 2- or 3-component point vector field -> 1-component Float64 array.
std::string add_divergence(Mesh64& mesh, const VectorCalculusOptions& options, const ProgressFn& progress = {});

struct MagnitudeOptions
{
    std::string field;
    FieldLocation location = FieldLocation::Point;
    std::string output_name; // empty: "|<field>|"
};

// L2 magnitude of a point or cell data array (real or complex) -> 1-component Float64 array.
std::string add_magnitude(Mesh64& mesh, const MagnitudeOptions& options, const ProgressFn& progress = {});

struct FieldConvertOptions
{
    std::string field;
    std::string output_name; // empty: same name
};

// Average a cell data array onto points (all components, real Float64).
std::string add_cell_to_point(Mesh64& mesh, const FieldConvertOptions& options, const ProgressFn& progress = {});

// Average a point data array onto cells (all components, real Float64).
std::string add_point_to_cell(Mesh64& mesh, const FieldConvertOptions& options, const ProgressFn& progress = {});

struct WarpOptions
{
    std::string field;  // 2- or 3-component point vector array
    double scale = 1.0; // displacement multiplier
    double phase = 0.0; // complex arrays: Re(u exp(i phase))
};

// Displaces mesh points in-place: x' = x + scale * u(x).
void warp_by_vector(Mesh64& mesh, const WarpOptions& options, const ProgressFn& progress = {});

} // namespace mesh_tools::proc

#pragma once

#include "core/mesh_types.hpp"
#include "core/progress.hpp"
#include "gradient.hpp" // FieldLocation

#include <Eigen/Dense>

#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace mesh_tools::proc
{

// How the anchors are thinned out (see sample_glyphs()).
enum class GlyphThinning
{
    Even,   // spatially even (one per cube of a uniform grid), see sample_glyphs()
    Stride, // every n-th anchor (`stride`), like ParaView; ignores max_glyphs
    None,   // all anchors
};

struct GlyphOptions
{
    std::string field; // vector array (2 or 3 components)
    // Complex arrays: the vector Re(u exp(i phase)), the field at the phase angle omega t of the
    // oscillation (0: the real part, -pi/2: the imaginary part). Real arrays: ignored.
    double phase = 0.0;
    FieldLocation location = FieldLocation::Point;
    bool surface_only = false; // point data: only nodes on the outer surface
    GlyphThinning thinning = GlyphThinning::Even;
    size_t max_glyphs = 20000; // Even: about this many glyphs at most
    size_t stride = 10;        // Stride: every n-th anchor
};

// Glyph anchors and vectors, ready to be instanced by a renderer.
struct GlyphSet
{
    std::vector<float> positions; // xyz per glyph, relative to the origin given to sample_glyphs()
    std::vector<float> vectors;   // xyz per glyph
    float max_magnitude = 0.0f;   // over the sampled glyphs (finite values)
    float min_magnitude = 0.0f;
    float spacing = 0.0f;  // typical distance between neighboring glyphs (for automatic sizing)
    size_t candidates = 0; // anchors before subsampling

    size_t size() const
    {
        return positions.size() / 3;
    }
};

// Samples a vector field for glyphs.
//
// Anchors are the mesh nodes (point data; optionally only `surface_nodes`) or
// the cell centers (cell data). With GlyphThinning::Even and more than
// `max_glyphs` anchors, they are thinned out evenly in space: space is divided
// into cubes whose size is chosen (bisection) so that at most `max_glyphs`
// cubes are occupied, and each cube keeps the anchor closest to its center.
// Dense regions therefore do not clutter, sparse regions keep their glyphs, and
// the result is stable (no random flicker when the count changes a little).
//
// `fallback_spacing` (e.g. the mean edge length) is the spacing when nothing is
// thinned out (scaled up for Stride). Anchors with a non-finite vector are skipped.
GlyphSet sample_glyphs(const Mesh64& mesh, const Eigen::Vector3d& origin, const GlyphOptions& options,
                       std::span<const uint32_t> surface_nodes, float fallback_spacing,
                       const ProgressFn& progress = {});

struct NormalGlyphOptions
{
    FieldLocation location = FieldLocation::Cell; // Cell: face normals; Point: area-weighted vertex normals
    bool flip = false;                            // reverse normal direction
    GlyphThinning thinning = GlyphThinning::Even;
    size_t max_glyphs = 10000;
    size_t stride = 10;
};

// Unit outward normals of the mesh's boundary surface as a GlyphSet (works on both
// surface meshes and 3D volume meshes via extract_surface()).
GlyphSet sample_normal_glyphs(const Mesh64& mesh, const Eigen::Vector3d& origin, const NormalGlyphOptions& options,
                              float fallback_spacing, const ProgressFn& progress = {});

} // namespace mesh_tools::proc

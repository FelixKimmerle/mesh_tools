#pragma once

#include "draw_chunks.hpp"

#include <Eigen/Dense>

#include <array>
#include <cstdint>
#include <vector>

namespace mesh_tools::viewer
{

struct MeshGeometry;

// The outer surface as the GPU likes it. MeshGeometry::surface_vertices has every corner of every face
// (about 140 bytes to read per triangle, three vertices to compute): handy for picking and for the gap
// of the exploded view, but slow for millions of triangles, above all on GPUs without memory of their
// own. Here neighboring faces share their corners (about 30 bytes and one vertex per triangle).
//
// What belongs to a whole face (normal, value of cell data) is stored in the first vertex of its
// triangles, which the shader takes it from (`flat`). So every face needs one vertex of its own: a
// corner that no other face has taken, or a copy.
struct DisplayVertex
{
    std::array<float, 3> position;
    std::array<int16_t, 2> normal; // of the face that owns the vertex (display_surface.vert unpacks it)
};

struct DisplaySurface
{
    std::vector<DisplayVertex> vertices;
    std::vector<uint16_t> indices; // triangle list, relative to DrawChunk::vertex_offset
    std::vector<uint32_t> source;  // the entry of surface_vertices behind every vertex (values, see display_scalars())
    std::vector<DrawChunk> chunks; // of `indices`
};

DisplaySurface build_display_surface(const MeshGeometry& geometry);

// The surface is closed and its faces look outward everywhere, so whoever is outside of it never sees
// the back of a face. False if there is any doubt: a hole, a flipped face, a part inside out.
// `volume_cells_only`: there are no surface cells, whose orientation the file decides.
bool is_closed_surface(const MeshGeometry& geometry, bool volume_cells_only);

} // namespace mesh_tools::viewer

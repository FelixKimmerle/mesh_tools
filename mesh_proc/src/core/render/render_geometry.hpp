#pragma once

#include "core/mesh_types.hpp"
#include "core/progress.hpp"
#include "core/spatial/bvh.hpp"
#include "core/topology/extraction.hpp"
#include "core/topology/mesh_topology.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

// Render-ready geometry of a mesh: flat arrays a GPU renderer (Vulkan, OpenGL,
// a CPU ray tracer, ...) can upload as they are. Plain data, no graphics API.
//
// Built from the topology extraction (outer surface or every cell, see
// TopologyMode) plus triangulation of the faces into simplices, so it is the
// render-side counterpart of the Mesh -> Mesh operations extract_surface() /
// extract_cell_surfaces() and triangulate().
namespace mesh_tools::proc
{

// Vertex of the triangulated surface. Vertices are duplicated per face (flat
// normals, per-face attributes). `center` is the center of the owning cell, so
// a vertex shader can shrink geometry towards it (exploded view); `block` is
// the cell block (e.g. for per-block colors).
struct SurfaceVertex
{
    std::array<float, 3> position;
    std::array<float, 3> normal;
    std::array<float, 3> center;
    uint32_t block;
};

// Vertex of edges (line list) and nodes (point list).
struct WireVertex
{
    std::array<float, 3> position;
    std::array<float, 3> center;
};

// The part of a RenderGeometry that belongs to one cell block. Geometry is
// grouped by block, so each block is one contiguous range per primitive type
// and blocks can be shown / hidden individually.
struct BlockRange
{
    uint32_t first_index = 0; // into surface_indices
    uint32_t index_count = 0;
    uint32_t first_edge_vertex = 0; // into edge_vertices
    uint32_t edge_vertex_count = 0;
    uint32_t first_node = 0; // into node_vertices
    uint32_t node_count = 0;
};

// BVH over the surface triangles of a RenderGeometry, grouped by cell: one BVH
// primitive per cell (its consecutive faces), so a tet mesh's exploded geometry
// needs a quarter of the primitives of a per-triangle BVH (faster to build).
// Boxes are conservative for any shrink towards the cell centers.
struct SurfaceBvh
{
    spatial::Bvh bvh;
    std::vector<uint32_t> group_first_triangle; // per group, plus the end (size groups + 1)

    struct Hit
    {
        uint32_t triangle = 0;
        float t = 0.0f;
    };

    // Closest triangle along the ray; `test(triangle, ray)` returns the hit
    // distance t (within [ray.t_min, ray.t_max]) or nullopt.
    template <typename TriangleTest> std::optional<Hit> closest_hit(const spatial::Ray& ray, TriangleTest&& test) const
    {
        uint32_t best_triangle = 0;
        auto group_test = [&](uint32_t group, const spatial::Ray& r) -> std::optional<float> {
            spatial::Ray local = r;
            std::optional<float> best;
            for (uint32_t t = group_first_triangle[group]; t < group_first_triangle[group + 1]; ++t)
                if (const std::optional<float> hit = test(t, local))
                {
                    best = hit;
                    best_triangle = t; // the BVH only accepts closer hits, so the last one wins
                    local.t_max = *hit;
                }
            return best;
        };
        const auto hit = bvh.closest_hit(ray, group_test);
        if (!hit)
            return std::nullopt;
        return Hit{best_triangle, hit->t};
    }
};

struct RenderGeometry
{
    std::vector<SurfaceVertex> surface_vertices;
    std::vector<uint32_t> surface_indices; // triangle list
    std::vector<WireVertex> edge_vertices; // line list (2 vertices per edge)
    std::vector<WireVertex> node_vertices; // point list
    std::vector<BlockRange> blocks;        // one per cell block of the source mesh
    float mean_edge_length = 0.0f;         // typical element size (node sprites scale with it)

    // --- Face bookkeeping (picking, highlighting, coloring) ---
    // Faces are stored sorted by (block, cell), so all faces of a cell are contiguous.
    std::vector<CellRef> face_cells;           // owning cell per face
    std::vector<uint32_t> face_first_index;    // first entry in surface_indices per face
    std::vector<uint32_t> surface_vertex_face; // face per surface vertex
    std::vector<uint32_t> surface_vertex_node; // mesh node per surface vertex

    // Optional acceleration structure over the surface triangles (build_surface_bvh()).
    std::shared_ptr<const SurfaceBvh> bvh;

    size_t face_count() const
    {
        return face_cells.size();
    }
    // Range [first, end) in surface_indices covering faces [face_begin, face_end).
    std::pair<uint32_t, uint32_t> index_range(size_t face_begin, size_t face_end) const
    {
        const uint32_t first = face_begin < face_first_index.size() ? face_first_index[face_begin]
                                                                    : static_cast<uint32_t>(surface_indices.size());
        const uint32_t end = face_end < face_first_index.size() ? face_first_index[face_end]
                                                                : static_cast<uint32_t>(surface_indices.size());
        return {first, end};
    }
    // Surface vertices [first, end) of a face, in polygon loop order (vertices are
    // stored per face, so they are contiguous; recovered from its triangles).
    std::pair<uint32_t, uint32_t> face_vertices(size_t face) const
    {
        const auto [first, end] = index_range(face, face + 1);
        uint32_t lo = std::numeric_limits<uint32_t>::max(), hi = 0;
        for (uint32_t i = first; i < end; ++i)
        {
            lo = std::min(lo, surface_indices[i]);
            hi = std::max(hi, surface_indices[i]);
        }
        return first < end ? std::pair{lo, hi + 1} : std::pair{0u, 0u};
    }
    // Faces [begin, end) of one cell (empty if the cell has no face here).
    std::pair<size_t, size_t> faces_of_cell(CellRef cell) const
    {
        const auto less = [](const CellRef& a, const CellRef& b) {
            return a.block != b.block ? a.block < b.block : a.cell < b.cell;
        };
        const auto [lo, hi] = std::equal_range(face_cells.begin(), face_cells.end(), cell, less);
        return {size_t(lo - face_cells.begin()), size_t(hi - face_cells.begin())};
    }
};

// Builds the render geometry of `mesh`:
//   TopologyMode::Boundary - the outer surface; shared edges / nodes once.
//   TopologyMode::PerCell  - every face / edge / node of every cell (exploded view).
// Faces are triangulated (quads split along the shorter diagonal) and get a flat
// normal oriented away from the owning 3D cell. Positions are stored relative
// to `origin` (float precision far from the coordinate origin). Parallel.
RenderGeometry build_render_geometry(const Mesh64& mesh, TopologyMode mode, const Eigen::Vector3d& origin,
                                     const ProgressFn& progress = {});

// Boxes of all surface triangles, conservative for any shrink towards the cell
// centers (each box also contains the owning cell center).
std::vector<spatial::Aabb> triangle_boxes(const RenderGeometry& geometry);

// BVH over the surface triangles, grouped by cell (see SurfaceBvh). Parallel.
std::shared_ptr<const SurfaceBvh> build_surface_bvh(const RenderGeometry& geometry);

// The topology face (MeshTopology id) of every render face: the link between what
// is drawn / picked and the unique ids (labels, selection by face). no_id for
// faces of cells the topology has no faces for. Parallel.
std::vector<uint32_t> topology_faces(const RenderGeometry& geometry, const MeshTopology& topology);

} // namespace mesh_tools::proc

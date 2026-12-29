#pragma once

#include "core/mesh_types.hpp"
#include "core/progress.hpp"
#include "core/spatial/bvh.hpp"
#include "core/topology/extraction.hpp"
#include "core/topology/mesh_topology.hpp"
#include "display_surface.hpp"
#include "draw_chunks.hpp"
#include "face_geometry.hpp"

#include <mutex>
#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

// Explicit render geometry of a mesh: flat arrays the GPU uploads as they are
// (GpuMesh, vertex layouts in vertex_formats.hpp). Used for the outer surface and
// for highlights; the exploded view of a whole mesh uses PerCellGeometry instead
// (nothing stored per face).
//
// Built from mesh_proc's topology extraction (outer surface or every cell, see
// proc::TopologyMode), triangulation and face normals.
namespace mesh_tools::viewer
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

// Vertex of edges (line list) and nodes (point list). `other` is the other end of
// the edge (edge_fade.glsl); nodes: the node itself.
struct WireVertex
{
    std::array<float, 3> position;
    std::array<float, 3> center;
    std::array<float, 3> other;
};

// A line that is no edge of a cell: nothing it could shrink towards.
inline void add_line(std::vector<WireVertex>& lines, const Eigen::Vector3f& a, const Eigen::Vector3f& b)
{
    const std::array<float, 3> p{a.x(), a.y(), a.z()}, q{b.x(), b.y(), b.z()};
    lines.push_back({p, p, q});
    lines.push_back({q, q, p});
}

// The part of a MeshGeometry that belongs to one cell block. Geometry is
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

// BVH over the surface triangles of a MeshGeometry, grouped by cell: one BVH
// primitive per cell (its consecutive faces), so a tet mesh's exploded geometry
// needs a quarter of the primitives of a per-triangle BVH (faster to build).
// Boxes are conservative for any shrink towards the cell centers.
struct SurfaceBvh
{
    proc::spatial::Bvh bvh;
    std::vector<uint32_t> group_first_triangle; // per group, plus the end (size groups + 1)

    struct Hit
    {
        uint32_t triangle = 0;
        float t = 0.0f;
    };

    // Closest triangle along the ray; `test(triangle, ray)` returns the hit
    // distance t (within [ray.t_min, ray.t_max]) or nullopt.
    template <typename TriangleTest>
    std::optional<Hit> closest_hit(const proc::spatial::Ray& ray, TriangleTest&& test) const
    {
        uint32_t best_triangle = 0;
        auto group_test = [&](uint32_t group, const proc::spatial::Ray& r) -> std::optional<float> {
            proc::spatial::Ray local = r;
            std::optional<float> best;
            for (uint32_t t = group_first_triangle[group]; t < group_first_triangle[group + 1]; ++t)
            {
                if (const std::optional<float> hit = test(t, local))
                {
                    best = hit;
                    best_triangle = t; // the BVH only accepts closer hits, so the last one wins
                    local.t_max = *hit;
                }
            }
            return best;
        };
        const auto hit = bvh.closest_hit(ray, group_test);
        if (!hit)
        {
            return std::nullopt;
        }
        return Hit{best_triangle, hit->t};
    }
};

struct MeshGeometry final : FaceGeometry
{
    std::vector<SurfaceVertex> surface_vertices;
    std::vector<uint32_t> surface_indices; // triangle list
    std::vector<WireVertex> edge_vertices; // line list (2 vertices per edge)
    std::vector<WireVertex> node_vertices; // point list
    std::vector<BlockRange> blocks;        // one per cell block of the source mesh
    float edge_length = 0.0f;              // mean edge length: typical element size (node sprites scale with it)

    // --- For drawing (GpuMesh): the same surface in a form that is faster to draw, and what is where ---
    DisplaySurface display;
    std::vector<DrawChunk> edge_chunks; // of edge_vertices
    std::vector<DrawChunk> node_chunks; // of node_vertices
    bool closed = false;                // is_closed_surface()

    // --- Face bookkeeping (picking, highlighting, coloring) ---
    // Faces are stored sorted by (block, cell), so all faces of a cell are contiguous.
    std::vector<proc::CellRef> face_cells;     // owning cell per face
    std::vector<uint32_t> face_first_index;    // first entry in surface_indices per face
    std::vector<uint32_t> surface_vertex_face; // face per surface vertex
    std::vector<uint32_t> surface_vertex_node; // mesh node per surface vertex

    // Acceleration structure over the surface triangles (build_surface_bvh()), built on first
    // use (see FaceGeometry::build_bvh()) and shared by copies of this geometry. Without
    // enable_bvh() there is none: closest_hit() / query_cells() find nothing (e.g. glyphs).
    void enable_bvh()
    {
        m_bvh = std::make_shared<LazyBvh>();
    }
    const SurfaceBvh* bvh() const;
    void build_bvh() const override
    {
        bvh();
    }

    // --- FaceGeometry ---
    size_t face_count() const override
    {
        return face_cells.size();
    }
    proc::CellRef face_cell(uint32_t face) const override
    {
        return face_cells[face];
    }
    Loop face_loop(uint32_t face, float shrink) const override;
    bool needs_face_ids() const override
    {
        return true;
    }
    std::vector<uint32_t> compute_face_ids(const proc::MeshTopology& topology) const override;
    uint32_t topology_face(uint32_t face, const proc::MeshTopology& topology,
                           const std::vector<uint32_t>* face_ids) const override;
    std::optional<Hit> closest_hit(const proc::spatial::Ray& ray, float shrink,
                                   std::span<const uint8_t> visible_blocks) const override;
    bool query_cells(const proc::spatial::Aabb& box,
                     const std::function<bool(uint32_t, uint32_t)>& visit) const override;
    float mean_edge_length() const override
    {
        return edge_length;
    }
    size_t triangle_count() const override
    {
        return surface_indices.size() / 3;
    }
    size_t edge_count() const override
    {
        return edge_vertices.size() / 2;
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
    std::pair<size_t, size_t> faces_of_cell(proc::CellRef cell) const
    {
        const auto less = [](const proc::CellRef& a, const proc::CellRef& b) {
            return a.block != b.block ? a.block < b.block : a.cell < b.cell;
        };
        const auto [lo, hi] = std::equal_range(face_cells.begin(), face_cells.end(), cell, less);
        return {size_t(lo - face_cells.begin()), size_t(hi - face_cells.begin())};
    }

  private:
    struct LazyBvh
    {
        std::once_flag once;
        std::shared_ptr<const SurfaceBvh> bvh;
    };
    std::shared_ptr<LazyBvh> m_bvh; // null: no BVH (enable_bvh())
};

// Builds the render geometry of `mesh`:
//   TopologyMode::Boundary - the outer surface; shared edges / nodes once.
//   TopologyMode::PerCell  - every face / edge / node of every cell (small meshes,
//                            e.g. the highlight of selected cells).
// Faces are triangulated (proc::triangulate_face) and get a flat normal oriented
// away from the owning 3D cell. Positions are stored relative to `origin` (float
// precision far from the coordinate origin). Parallel.
MeshGeometry build_mesh_geometry(const proc::Mesh64& mesh, proc::TopologyMode mode, const Eigen::Vector3d& origin,
                                 const proc::ProgressFn& progress = {});

// BVH over the surface triangles, grouped by cell (see SurfaceBvh). Parallel.
std::shared_ptr<const SurfaceBvh> build_surface_bvh(const MeshGeometry& geometry);

} // namespace mesh_tools::viewer

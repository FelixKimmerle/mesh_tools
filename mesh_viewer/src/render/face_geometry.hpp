#pragma once

#include "core/mesh_types.hpp"
#include "core/spatial/ray.hpp"
#include "core/topology/mesh_topology.hpp"

#include <Eigen/Dense>

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <vector>

namespace mesh_tools::viewer
{

// The faces the viewport draws of one object, as the CPU sees them (ray picking,
// id labels). Two implementations:
//   MeshGeometry     explicit triangles in memory (outer surface, highlights)
//   PerCellGeometry  every face of every cell, computed from the mesh on demand
//                    (exploded view; drawn by vertex pulling, see GpuCells)
// Face ids are the ones the GPU picker writes, so both picking paths agree.
// Positions are model space (relative to the object's origin) with the
// exploded-view shrink applied exactly like the vertex shaders do it.
class FaceGeometry
{
  public:
    virtual ~FaceGeometry() = default;

    virtual size_t face_count() const = 0;
    virtual proc::CellRef face_cell(uint32_t face) const = 0;

    // A face as a polygon loop: mesh node ids and shrunk model-space positions.
    struct Loop
    {
        uint8_t size = 0;
        std::array<uint32_t, 4> nodes{};
        std::array<Eigen::Vector3f, 4> points{};
    };
    virtual Loop face_loop(uint32_t face, float shrink) const = 0;

    // The topology face (MeshTopology id) of a face, or proc::no_id. Geometries with
    // needs_face_ids() look it up in `face_ids` (compute_face_ids(), built once in the
    // background); the others know it from their structure and ignore it.
    virtual bool needs_face_ids() const
    {
        return false;
    }
    virtual std::vector<uint32_t> compute_face_ids(const proc::MeshTopology&) const
    {
        return {};
    }
    virtual uint32_t topology_face(uint32_t face, const proc::MeshTopology& topology,
                                   const std::vector<uint32_t>* face_ids) const = 0;

    struct Hit
    {
        uint32_t face = 0;
        float t = 0.0f;
    };
    // Closest face along a model-space ray (within [t_min, t_max]); faces of hidden
    // blocks (`visible_blocks[b] == 0`) are skipped.
    virtual std::optional<Hit> closest_hit(const proc::spatial::Ray& ray, float shrink,
                                           std::span<const uint8_t> visible_blocks) const = 0;

    // Calls visit(first_face, end_face) with the faces of every cell whose box
    // (valid for any shrink) overlaps `box`. Stops when visit returns false and
    // returns false then.
    virtual bool query_cells(const proc::spatial::Aabb& box,
                             const std::function<bool(uint32_t, uint32_t)>& visit) const = 0;

    // Builds the ray tracing BVH behind closest_hit() / query_cells() now; otherwise the first
    // query builds it. Thread-safe. Interactive scenes call it in the background right after
    // adding a mesh, so the first pick is instant; render-only scenes (batch screenshots,
    // Python images) never pay for it unless id labels need ray hits.
    virtual void build_bvh() const {}

    // Typical element size (node sprites, glyph spacing).
    virtual float mean_edge_length() const = 0;
    virtual size_t triangle_count() const = 0;
    virtual size_t edge_count() const = 0;
};

inline bool block_shown(std::span<const uint8_t> visible_blocks, uint32_t block)
{
    return block >= visible_blocks.size() || visible_blocks[block] != 0;
}

} // namespace mesh_tools::viewer

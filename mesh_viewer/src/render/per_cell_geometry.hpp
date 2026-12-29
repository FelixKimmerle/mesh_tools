#pragma once

#include "core/mesh_types.hpp"
#include "core/progress.hpp"
#include "core/spatial/bvh.hpp"
#include "core/topology/element_boundary.hpp"
#include "draw_chunks.hpp"
#include "face_geometry.hpp"

#include <Eigen/Dense>

#include <cstdint>
#include <mutex>
#include <span>
#include <vector>

namespace mesh_tools::viewer
{

// One cell block of a PerCellGeometry. Its faces / edges / nodes are numbered
// per cell, so (cell, local index) is all a shader or a ray test needs:
//   face id     first_face + cell * faces.size() + k  (k: proc::face_loops() index)
//   triangles   triangles_per_cell per cell (quads give 2), drawn as 3 vertices each
//   edges       edges.size() per cell (proc::edge_node_pairs()), nodes: nodes_per_cell
struct PerCellBlock
{
    uint32_t first_cell = 0; // global cell index (over all blocks) of its first cell
    uint32_t num_cells = 0;
    uint32_t nodes_per_cell = 0;
    uint32_t first_connectivity = 0; // into PerCellGeometry::connectivity
    uint32_t first_face = 0;
    uint32_t triangles_per_cell = 0;
    uint8_t dim = 0;
    bool drawn = false; // supported element type (others are skipped, like the outer surface does)
    std::span<const proc::FaceLoop> faces;
    std::span<const std::array<uint8_t, 2>> edges;
};

// The exploded view without storing anything per face: the mesh itself (node
// positions, connectivity, cell centers, in float / uint32 relative to the
// object origin), from which the vertex shaders (GpuCells) and the CPU (ray
// picking, id labels) derive every face, edge and node of every cell on demand.
// The faces / edges per element type come from mesh_proc (face_loops(),
// edge_node_pairs()), numbered like MeshTopology. Picking uses a BVH over cells.
class PerCellGeometry final : public FaceGeometry
{
  public:
    PerCellGeometry(const proc::Mesh64& mesh, const Eigen::Vector3d& origin, const proc::ProgressFn& progress = {});

    // --- Data (uploaded as is by GpuCells) ---
    const std::vector<float>& positions() const // 3 per node, relative to the origin
    {
        return m_positions;
    }
    const std::vector<uint32_t>& connectivity() const // drawn blocks only
    {
        return m_connectivity;
    }
    const std::vector<float>& centers() const // 3 per cell (global cell index), vertex averages
    {
        return m_centers;
    }
    const std::vector<PerCellBlock>& blocks() const
    {
        return m_blocks;
    }
    // The order to draw cells in, neighbors together: per block, the cell to draw at every place (at
    // first_cell + place).
    const std::vector<uint32_t>& draw_order() const
    {
        return m_draw_order;
    }
    // What is where, for leaving out what does not show. `first` and `count` are places of the order.
    const std::vector<DrawChunk>& chunks() const
    {
        return m_chunks;
    }
    size_t num_cells() const
    {
        return m_centers.size() / 3;
    }
    size_t num_nodes() const
    {
        return m_positions.size() / 3;
    }
    // Block of a global cell index.
    uint32_t block_of_cell(uint32_t global_cell) const;
    size_t node_count() const; // node copies drawn (every cell its own)

    // --- FaceGeometry ---
    size_t face_count() const override
    {
        return m_face_count;
    }
    proc::CellRef face_cell(uint32_t face) const override;
    Loop face_loop(uint32_t face, float shrink) const override;
    uint32_t topology_face(uint32_t face, const proc::MeshTopology& topology,
                           const std::vector<uint32_t>* face_ids) const override;
    void build_bvh() const override
    {
        bvh();
    }
    std::optional<Hit> closest_hit(const proc::spatial::Ray& ray, float shrink,
                                   std::span<const uint8_t> visible_blocks) const override;
    bool query_cells(const proc::spatial::Aabb& box,
                     const std::function<bool(uint32_t, uint32_t)>& visit) const override;
    float mean_edge_length() const override
    {
        return m_mean_edge_length;
    }
    size_t triangle_count() const override;
    size_t edge_count() const override;

  private:
    void make_chunks();
    struct FaceRef
    {
        uint32_t block, cell, local;
    };
    FaceRef locate(uint32_t face) const;
    Eigen::Vector3f node(uint32_t id) const
    {
        return {m_positions[3 * id], m_positions[3 * id + 1], m_positions[3 * id + 2]};
    }
    Eigen::Vector3f center(uint32_t global_cell) const
    {
        return {m_centers[3 * global_cell], m_centers[3 * global_cell + 1], m_centers[3 * global_cell + 2]};
    }

    std::vector<float> m_positions;
    std::vector<uint32_t> m_connectivity;
    std::vector<float> m_centers;
    std::vector<PerCellBlock> m_blocks;
    std::vector<uint32_t> m_draw_order;
    std::vector<DrawChunk> m_chunks;
    // Over global cell indices, from the data above (no mesh needed): built on first use or by
    // build_bvh() (FaceGeometry::build_bvh()).
    const proc::spatial::Bvh& bvh() const;
    mutable std::once_flag m_bvh_once;
    mutable proc::spatial::Bvh m_bvh;
    size_t m_face_count = 0;
    float m_mean_edge_length = 0.0f;
};

} // namespace mesh_tools::viewer

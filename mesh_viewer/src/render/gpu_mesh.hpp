#pragma once

#include "draw_chunks.hpp"
#include "mesh_geometry.hpp"
#include "vulkan/buffer.hpp"

#include <Eigen/Dense>
#include <volk.h>

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace mesh_tools::viewer
{

class VulkanContext;

// GPU buffers of one MeshGeometry: the surface, edge lines and node points, drawable per cell block.
//
// The surface is there twice: MeshGeometry::display to look at, and every corner of every face for the
// rest (gap of the exploded view, picking, highlights).
class GpuMesh
{
  public:
    GpuMesh(const VulkanContext& ctx, const MeshGeometry& geometry);

    // `visible_blocks[i] == 0` hides block i; an empty span draws everything. `culler` leaves out what
    // does not show in the picture (none: draws everything).

    // The surface without a gap (display_surface_layout()). `scalars`: values for color mapping, one per
    // display vertex (display_scalars()), null: none.
    void draw_display_surface(VkCommandBuffer cb, std::span<const uint8_t> visible_blocks, const Buffer* scalars,
                              const std::optional<ChunkCuller>& culler) const;
    // The surface with every cell on its own (surface_vertex_layout_with_scalars()). `scalars`: one per
    // surface vertex (vertex_scalars()).
    void draw_surface(VkCommandBuffer cb, std::span<const uint8_t> visible_blocks = {},
                      const Buffer* scalars = nullptr) const;
    // Binds the vertices of draw_display_surface() / draw_surface() for draws with indices of their own
    // (SurfaceOrder).
    void bind_display_surface(VkCommandBuffer cb, const Buffer* scalars) const;
    void bind_surface(VkCommandBuffer cb, const Buffer* scalars) const;
    void draw_edges(VkCommandBuffer cb, std::span<const uint8_t> visible_blocks = {},
                    const std::optional<ChunkCuller>& culler = {}) const;
    void draw_nodes(VkCommandBuffer cb, std::span<const uint8_t> visible_blocks = {},
                    const std::optional<ChunkCuller>& culler = {}) const;

    // Surface with the per-vertex face id as a second vertex binding (GPU picking).
    void draw_surface_ids(VkCommandBuffer cb, std::span<const uint8_t> visible_blocks = {}) const;
    // Triangles [first_index, first_index + index_count) of the surface (selection highlight).
    void draw_surface_range(VkCommandBuffer cb, uint32_t first_index, uint32_t index_count) const;

    // Without gap and transparency nobody outside of it sees the back of a face (MeshGeometry::closed),
    // see ChunkCuller::skip_back().
    bool closed() const
    {
        return m_closed;
    }
    // Box of the surface.
    const Eigen::Vector3f& lo() const
    {
        return m_lo;
    }
    const Eigen::Vector3f& hi() const
    {
        return m_hi;
    }

    uint32_t triangle_count() const
    {
        return m_index_count / 3;
    }
    uint32_t edge_count() const
    {
        return m_edge_vertex_count / 2;
    }
    uint32_t node_count() const
    {
        return m_node_vertex_count;
    }
    const std::vector<BlockRange>& blocks() const
    {
        return m_blocks;
    }
    // Bytes of all its GPU buffers.
    VkDeviceSize memory_size() const
    {
        return m_surface_vertices.size() + m_surface_indices.size() + m_edge_vertices.size() + m_node_vertices.size() +
               m_surface_face_ids.size() + m_no_scalars.size() + m_display_vertices.size() + m_display_indices.size();
    }

  private:
    // The surface with `per_vertex` as vertex binding 1 (scalars or face ids).
    void draw_surface_with(VkCommandBuffer cb, const Buffer& per_vertex, std::span<const uint8_t> visible) const;

    Buffer m_surface_vertices;
    Buffer m_surface_indices;
    Buffer m_edge_vertices;
    Buffer m_node_vertices;
    Buffer m_surface_face_ids;
    Buffer m_no_scalars; // zeros, where the shaders need values and nobody looks at them
    Buffer m_display_vertices;
    Buffer m_display_indices;
    uint32_t m_index_count = 0;
    uint32_t m_edge_vertex_count = 0;
    uint32_t m_node_vertex_count = 0;
    std::vector<BlockRange> m_blocks;
    std::vector<DrawChunk> m_surface_chunks;
    std::vector<DrawChunk> m_edge_chunks;
    std::vector<DrawChunk> m_node_chunks;
    Eigen::Vector3f m_lo, m_hi;
    bool m_closed = false;
};

} // namespace mesh_tools::viewer

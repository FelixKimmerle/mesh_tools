#pragma once

#include "mesh_geometry.hpp"
#include "vulkan/buffer.hpp"

#include <volk.h>

#include <cstdint>
#include <span>
#include <vector>

namespace mesh_tools::viewer
{

class VulkanContext;

// GPU buffers of one MeshGeometry: indexed triangles, edge lines and node points,
// drawable per cell block.
class GpuMesh
{
  public:
    GpuMesh(const VulkanContext& ctx, const MeshGeometry& geometry);

    // `visible_blocks[i] == 0` hides block i; an empty span draws everything.
    // The surface binds the per-vertex scalars as binding 1 (surface_vertex_layout_with_scalars()).
    // If `scalars` is non-null, it is bound instead of the mesh's default scalar buffer (per-view coloring).
    void draw_surface(VkCommandBuffer cb, std::span<const uint8_t> visible_blocks = {},
                      const Buffer* scalars = nullptr) const;
    void draw_edges(VkCommandBuffer cb, std::span<const uint8_t> visible_blocks = {}) const;
    void draw_nodes(VkCommandBuffer cb, std::span<const uint8_t> visible_blocks = {}) const;

    // Surface with the per-vertex face id as a second vertex binding (GPU picking).
    void draw_surface_ids(VkCommandBuffer cb, std::span<const uint8_t> visible_blocks = {}) const;
    // Triangles [first_index, first_index + index_count) of the surface (selection highlight).
    void draw_surface_range(VkCommandBuffer cb, uint32_t first_index, uint32_t index_count) const;

    // Replaces the per-vertex scalars used for color mapping (one per surface vertex,
    // see vertex_scalars()). Waits for the device to be idle.
    void set_scalars(const VulkanContext& ctx, std::span<const float> scalars);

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
               m_surface_face_ids.size() + m_surface_scalars.size();
    }

  private:
    // The surface with `per_vertex` as vertex binding 1 (scalars or face ids).
    void draw_surface_with(VkCommandBuffer cb, const Buffer& per_vertex, std::span<const uint8_t> visible) const;

    Buffer m_surface_vertices;
    Buffer m_surface_indices;
    Buffer m_edge_vertices;
    Buffer m_node_vertices;
    Buffer m_surface_face_ids;
    Buffer m_surface_scalars; // float per surface vertex (zeros until set_scalars())
    uint32_t m_index_count = 0;
    uint32_t m_edge_vertex_count = 0;
    uint32_t m_node_vertex_count = 0;
    std::vector<BlockRange> m_blocks;
};

} // namespace mesh_tools::viewer

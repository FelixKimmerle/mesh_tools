#include "gpu_mesh.hpp"

#include "vulkan/context.hpp"

#include <algorithm>
#include <utility>
#include <vector>

namespace mesh_tools::viewer
{

namespace
{

// Calls draw(first, count) for every run of consecutive visible blocks
// (one call when everything is visible).
template <typename RangeOf, typename Draw>
void for_visible_runs(const std::vector<BlockRange>& blocks, std::span<const uint8_t> visible, uint32_t total,
                      RangeOf range_of, Draw draw)
{
    if (visible.empty() || blocks.empty())
    {
        if (total > 0)
        {
            draw(0u, total);
        }
        return;
    }
    uint32_t run_first = 0, run_count = 0;
    for (size_t b = 0; b < blocks.size(); ++b)
    {
        const auto [first, count] = range_of(blocks[b]);
        const bool shown = b >= visible.size() || visible[b] != 0;
        if (shown && count > 0)
        {
            if (run_count > 0 && run_first + run_count == first)
            {
                run_count += count;
            }
            else
            {
                if (run_count > 0)
                {
                    draw(run_first, run_count);
                }
                run_first = first;
                run_count = count;
            }
        }
    }
    if (run_count > 0)
    {
        draw(run_first, run_count);
    }
}

void bind_vertices(VkCommandBuffer cb, const Buffer& buffer)
{
    const VkBuffer vb = buffer.handle();
    const VkDeviceSize offset = 0;
    vkCmdBindVertexBuffers(cb, 0, 1, &vb, &offset);
}

void bind_with(VkCommandBuffer cb, const Buffer& vertices, const Buffer& per_vertex)
{
    const VkBuffer vbs[2] = {vertices.handle(), per_vertex.handle()};
    const VkDeviceSize offsets[2] = {0, 0};
    vkCmdBindVertexBuffers(cb, 0, 2, vbs, offsets);
}

} // namespace

GpuMesh::GpuMesh(const VulkanContext& ctx, const MeshGeometry& g)
    : m_surface_vertices(Buffer::create_device_local(ctx, std::span<const SurfaceVertex>(g.surface_vertices),
                                                     VK_BUFFER_USAGE_VERTEX_BUFFER_BIT)),
      m_surface_indices(Buffer::create_device_local(ctx, std::span<const uint32_t>(g.surface_indices),
                                                    VK_BUFFER_USAGE_INDEX_BUFFER_BIT)),
      m_edge_vertices(Buffer::create_device_local(ctx, std::span<const WireVertex>(g.edge_vertices),
                                                  VK_BUFFER_USAGE_VERTEX_BUFFER_BIT)),
      m_node_vertices(Buffer::create_device_local(ctx, std::span<const WireVertex>(g.node_vertices),
                                                  VK_BUFFER_USAGE_VERTEX_BUFFER_BIT)),
      m_surface_face_ids(Buffer::create_device_local(ctx, std::span<const uint32_t>(g.surface_vertex_face),
                                                     VK_BUFFER_USAGE_VERTEX_BUFFER_BIT)),
      m_no_scalars(Buffer::create_device_local(
          ctx,
          std::span<const float>(
              std::vector<float>(std::max<size_t>({g.surface_vertices.size(), g.display.vertices.size(), 1}), 0.0f)),
          VK_BUFFER_USAGE_VERTEX_BUFFER_BIT)),
      m_display_vertices(Buffer::create_device_local(ctx, std::span<const DisplayVertex>(g.display.vertices),
                                                     VK_BUFFER_USAGE_VERTEX_BUFFER_BIT)),
      m_display_indices(Buffer::create_device_local(ctx, std::span<const uint16_t>(g.display.indices),
                                                    VK_BUFFER_USAGE_INDEX_BUFFER_BIT)),
      m_index_count(static_cast<uint32_t>(g.surface_indices.size())),
      m_edge_vertex_count(static_cast<uint32_t>(g.edge_vertices.size())),
      m_node_vertex_count(static_cast<uint32_t>(g.node_vertices.size())), m_blocks(g.blocks),
      m_surface_chunks(g.display.chunks), m_edge_chunks(g.edge_chunks), m_node_chunks(g.node_chunks),
      m_lo(DrawChunk{}.lo), m_hi(DrawChunk{}.hi), m_closed(g.closed)
{
    for (const DrawChunk& c : m_surface_chunks)
    {
        m_lo = m_lo.cwiseMin(c.lo);
        m_hi = m_hi.cwiseMax(c.hi);
    }
}

void GpuMesh::bind_display_surface(VkCommandBuffer cb, const Buffer* scalars) const
{
    bind_with(cb, m_display_vertices, scalars ? *scalars : m_no_scalars);
}

void GpuMesh::bind_surface(VkCommandBuffer cb, const Buffer* scalars) const
{
    bind_with(cb, m_surface_vertices, scalars ? *scalars : m_no_scalars);
}

void GpuMesh::draw_display_surface(VkCommandBuffer cb, std::span<const uint8_t> visible, const Buffer* scalars,
                                   const std::optional<ChunkCuller>& culler) const
{
    if (m_surface_chunks.empty())
    {
        return;
    }
    bind_display_surface(cb, scalars);
    vkCmdBindIndexBuffer(cb, m_display_indices.handle(), 0, VK_INDEX_TYPE_UINT16);
    draw_visible_chunks(
        m_surface_chunks, visible, culler, [cb](uint32_t first, uint32_t count, const DrawChunk& chunk) {
            vkCmdDrawIndexed(cb, count, 1, first, chunk.vertex_offset, chunk.block); // instance index = block
        });
}

void GpuMesh::draw_surface_with(VkCommandBuffer cb, const Buffer& per_vertex, std::span<const uint8_t> visible) const
{
    if (m_index_count == 0 || !per_vertex.valid())
    {
        return;
    }
    bind_with(cb, m_surface_vertices, per_vertex);
    vkCmdBindIndexBuffer(cb, m_surface_indices.handle(), 0, VK_INDEX_TYPE_UINT32);
    for_visible_runs(
        m_blocks, visible, m_index_count, [](const BlockRange& r) { return std::pair{r.first_index, r.index_count}; },
        [cb](uint32_t first, uint32_t count) { vkCmdDrawIndexed(cb, count, 1, first, 0, 0); });
}

void GpuMesh::draw_surface(VkCommandBuffer cb, std::span<const uint8_t> visible, const Buffer* scalars) const
{
    draw_surface_with(cb, scalars ? *scalars : m_no_scalars, visible);
}

void GpuMesh::draw_surface_ids(VkCommandBuffer cb, std::span<const uint8_t> visible) const
{
    draw_surface_with(cb, m_surface_face_ids, visible);
}

void GpuMesh::draw_surface_range(VkCommandBuffer cb, uint32_t first_index, uint32_t index_count) const
{
    if (index_count == 0 || first_index + index_count > m_index_count)
    {
        return;
    }
    bind_vertices(cb, m_surface_vertices);
    vkCmdBindIndexBuffer(cb, m_surface_indices.handle(), 0, VK_INDEX_TYPE_UINT32);
    vkCmdDrawIndexed(cb, index_count, 1, first_index, 0, 0);
}

void GpuMesh::draw_edges(VkCommandBuffer cb, std::span<const uint8_t> visible,
                         const std::optional<ChunkCuller>& culler) const
{
    if (m_edge_vertex_count == 0)
    {
        return;
    }
    bind_vertices(cb, m_edge_vertices);
    draw_visible_chunks(m_edge_chunks, visible, culler,
                        [cb](uint32_t first, uint32_t count, const DrawChunk&) { vkCmdDraw(cb, count, 1, first, 0); });
}

void GpuMesh::draw_nodes(VkCommandBuffer cb, std::span<const uint8_t> visible,
                         const std::optional<ChunkCuller>& culler) const
{
    if (m_node_vertex_count == 0)
    {
        return;
    }
    bind_vertices(cb, m_node_vertices);
    draw_visible_chunks(m_node_chunks, visible, culler,
                        [cb](uint32_t first, uint32_t count, const DrawChunk&) { vkCmdDraw(cb, count, 1, first, 0); });
}

} // namespace mesh_tools::viewer

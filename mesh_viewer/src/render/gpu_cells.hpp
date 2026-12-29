#pragma once

#include "draw_chunks.hpp"
#include "per_cell_geometry.hpp"
#include "vulkan/buffer.hpp"

#include <volk.h>

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace mesh_tools::viewer
{

class VulkanContext;

// Layout of the descriptor set of GpuCells (storage buffers read by the cell_*.vert
// shaders, see shaders/cells.glsl). Every pipeline drawing cells creates one; layouts
// created this way are identical, hence compatible with every GpuCells' set.
class CellSetLayout
{
  public:
    explicit CellSetLayout(const VulkanContext& ctx);
    ~CellSetLayout();
    CellSetLayout(const CellSetLayout&) = delete;
    CellSetLayout& operator=(const CellSetLayout&) = delete;

    VkDescriptorSetLayout handle() const
    {
        return m_layout;
    }

  private:
    const VulkanContext& m_ctx;
    VkDescriptorSetLayout m_layout = VK_NULL_HANDLE;
};

// The exploded view on the GPU by vertex pulling: no vertex buffers. The vertex
// shaders read node positions, connectivity and cell centers from storage buffers
// and derive every face triangle / edge / node of every cell from gl_VertexIndex
// with per-element-type tables (proc::face_loops(), proc::edge_node_pairs()).
// One draw per cell block, the block index passed as the instance index.
//
// Memory is the mesh itself (~80 MB for 2.5M tets) instead of a copy of every
// face, edge and node per cell (~2.5 GB).
class GpuCells
{
  public:
    GpuCells(const VulkanContext& ctx, const PerCellGeometry& geometry);
    ~GpuCells();
    GpuCells(const GpuCells&) = delete;
    GpuCells& operator=(const GpuCells&) = delete;

    // Binds the set as `set` of `layout` (a pipeline made with a CellSetLayout there)
    // and draws the visible blocks (`visible_blocks[b] == 0` hides block b).
    // `culler` leaves out what does not show in the picture (none: draws everything).
    // If `override_set` is non-null, it is bound instead of the default descriptor set (per-view coloring).
    void draw_surface(VkCommandBuffer cb, VkPipelineLayout layout, uint32_t set,
                      std::span<const uint8_t> visible_blocks = {}, const std::optional<ChunkCuller>& culler = {},
                      VkDescriptorSet override_set = VK_NULL_HANDLE) const;
    // Only binds the set, for draws with indices of their own (SurfaceOrder).
    void bind(VkCommandBuffer cb, VkPipelineLayout layout, uint32_t set, VkDescriptorSet override_set) const;
    void draw_edges(VkCommandBuffer cb, VkPipelineLayout layout, uint32_t set,
                    std::span<const uint8_t> visible_blocks = {}, const std::optional<ChunkCuller>& culler = {}) const;
    void draw_nodes(VkCommandBuffer cb, VkPipelineLayout layout, uint32_t set,
                    std::span<const uint8_t> visible_blocks = {}, const std::optional<ChunkCuller>& culler = {}) const;
    // The faces of one block (selection highlight).
    void draw_block_surface(VkCommandBuffer cb, VkPipelineLayout layout, uint32_t set, uint32_t block) const;

    // Values for color mapping: one per node (point data) or per cell (global cell
    // index, cell data); empty for none.
    enum class ScalarMode : uint32_t
    {
        None = 0,
        Point = 1,
        Cell = 2,
    };

    // An independent scalar buffer + descriptor set sharing this GpuCells' geometry buffers,
    // allowing multiple viewports to color the same exploded mesh by different fields in one frame.
    struct ScalarSet
    {
        const VulkanContext* ctx = nullptr;
        Buffer block_info;
        Buffer scalars;
        VkDescriptorPool pool = VK_NULL_HANDLE;
        VkDescriptorSet set = VK_NULL_HANDLE;

        ScalarSet() = default;
        ~ScalarSet();
        ScalarSet(ScalarSet&& other) noexcept;
        ScalarSet& operator=(ScalarSet&& other) noexcept;
        ScalarSet(const ScalarSet&) = delete;
        ScalarSet& operator=(const ScalarSet&) = delete;
    };

    // Allocates an independent ScalarSet referencing this GpuCells' geometry buffers.
    // Must not outlive this GpuCells.
    ScalarSet create_scalar_set(ScalarMode mode, std::span<const float> values) const;

    // Replaces the default scalar buffer. Waits for the device to be idle.
    void set_scalars(ScalarMode mode, std::span<const float> values);

    // Bytes of all its GPU buffers.
    VkDeviceSize memory_size() const;

  private:
    enum class Kind
    {
        Surface,
        Edges,
        Nodes
    };
    void draw(VkCommandBuffer cb, VkPipelineLayout layout, uint32_t set, Kind kind,
              std::span<const uint8_t> visible_blocks, const std::optional<ChunkCuller>& culler, int only_block,
              VkDescriptorSet override_set = VK_NULL_HANDLE) const;
    Buffer make_block_info(ScalarMode mode) const;
    void write_descriptors(VkDescriptorSet dst, const Buffer& block_info, const Buffer& scalars) const;

    const VulkanContext& m_ctx;
    std::vector<PerCellBlock> m_blocks;
    std::vector<DrawChunk> m_chunks;
    // Connectivity and centers in the order the cells are drawn in, m_cell_ids says which cell it is.
    Buffer m_positions, m_connectivity, m_centers, m_block_info, m_tables, m_scalars, m_cell_ids;
    VkDescriptorSetLayout m_layout = VK_NULL_HANDLE;
    VkDescriptorPool m_pool = VK_NULL_HANDLE;
    VkDescriptorSet m_set = VK_NULL_HANDLE;
    std::vector<uint32_t> m_table_offsets; // per block
};

} // namespace mesh_tools::viewer

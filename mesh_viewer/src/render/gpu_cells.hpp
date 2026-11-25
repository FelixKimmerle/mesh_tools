#pragma once

#include "per_cell_geometry.hpp"
#include "vulkan/buffer.hpp"

#include <vulkan/vulkan.h>

#include <cstdint>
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
    void draw_surface(VkCommandBuffer cb, VkPipelineLayout layout, uint32_t set,
                      std::span<const uint8_t> visible_blocks = {}) const;
    void draw_edges(VkCommandBuffer cb, VkPipelineLayout layout, uint32_t set,
                    std::span<const uint8_t> visible_blocks = {}) const;
    void draw_nodes(VkCommandBuffer cb, VkPipelineLayout layout, uint32_t set,
                    std::span<const uint8_t> visible_blocks = {}) const;
    // The faces of one block (selection highlight).
    void draw_block_surface(VkCommandBuffer cb, VkPipelineLayout layout, uint32_t set, uint32_t block) const;

    // Values for color mapping: one per node (point data) or per cell (global cell
    // index, cell data); empty for none. Waits for the device to be idle.
    enum class ScalarMode : uint32_t
    {
        None = 0,
        Point = 1,
        Cell = 2,
    };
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
              std::span<const uint8_t> visible_blocks, int only_block) const;
    void upload_blocks(ScalarMode mode);
    void write_descriptors();

    const VulkanContext& m_ctx;
    std::vector<PerCellBlock> m_blocks;
    Buffer m_positions, m_connectivity, m_centers, m_block_info, m_tables, m_scalars;
    VkDescriptorSetLayout m_layout = VK_NULL_HANDLE;
    VkDescriptorPool m_pool = VK_NULL_HANDLE;
    VkDescriptorSet m_set = VK_NULL_HANDLE;
    std::vector<uint32_t> m_table_offsets; // per block
};

} // namespace mesh_tools::viewer

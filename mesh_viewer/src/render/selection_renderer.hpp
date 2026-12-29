#pragma once

#include "gpu_cells.hpp"
#include "render_settings.hpp"
#include "vulkan/image.hpp"
#include "vulkan/pipeline.hpp"
#include "vulkan/sampled_image_set.hpp"

#include <Eigen/Dense>
#include <volk.h>

#include <array>
#include <cstdint>
#include <optional>
#include <span>

namespace mesh_tools::viewer
{

class VulkanContext;
class GpuMesh;
struct DrawPushConstants;

// What to highlight: a triangle range of an explicit mesh, or the faces of the
// per-cell geometry (one block, or all visible blocks).
struct HighlightItem
{
    const GpuMesh* mesh = nullptr;
    Eigen::Matrix4d model = Eigen::Matrix4d::Identity();
    uint32_t first_index = 0;
    uint32_t index_count = 0;

    const GpuCells* cells = nullptr;         // instead of `mesh`
    int block = -1;                          // cells: one block, or -1 for all of `visible_blocks`
    std::span<const uint8_t> visible_blocks; // cells, block == -1

    // A tint in this color (alpha: its strength) and no outline (marked cells); none: the
    // selection's fill and outline.
    std::optional<std::array<float, 4>> fill;
    uint64_t object = 0; // the mesh it belongs to (ObjectId)
};

// Draws the selection in two layers:
//
//  1. Fill: the selected triangles again with a translucent color. Same vertices
//     and depth bias as the surface, depth test LESS_OR_EQUAL, no depth write:
//     only the *visible* part is tinted.
//  2. Outline: the selected triangles are rendered without depth test into a
//     single-channel mask (record_mask(), before the main pass). A full-screen
//     pass then draws the outline color on every pixel outside the mask that has
//     a mask pixel within `outline_width` (record_overlay()). The outline has a
//     constant screen width and also shows parts hidden behind other geometry,
//     which helps to locate interior cells.
//
// Compared to a stencil outline this needs no stencil buffer, no extra geometry
// and works for flat (2D) cells, where extruding along normals fails.
class SelectionRenderer
{
  public:
    SelectionRenderer(const VulkanContext& ctx, VkRenderPass main_pass, VkSampleCountFlagBits main_samples);
    ~SelectionRenderer();

    SelectionRenderer(const SelectionRenderer&) = delete;
    SelectionRenderer& operator=(const SelectionRenderer&) = delete;

    // Mask size must match the viewport target. Waits for the device when recreating.
    void resize(uint32_t width, uint32_t height);

    // Outside any render pass, before the main viewport pass, which draws the top left `part` of the target.
    void record_mask(VkCommandBuffer cb, const Frustum& eye, std::span<const HighlightItem> items, float shrink,
                     VkExtent2D part) const;
    // Inside the main viewport pass, after the scene geometry.
    void record_overlay(VkCommandBuffer cb, const Frustum& eye, std::span<const HighlightItem> items, float shrink,
                        const HighlightStyle& style) const;

  private:
    void create_mask_pass();

    const VulkanContext& m_ctx;
    uint32_t m_width = 0, m_height = 0;

    Image m_mask;
    VkRenderPass m_mask_pass = VK_NULL_HANDLE;
    VkFramebuffer m_mask_framebuffer = VK_NULL_HANDLE;
    SampledImageSet m_mask_set; // the mask, sampled by the outline pass (nearest)

    void draw(VkCommandBuffer cb, const Pipeline& mesh_pipeline, const Pipeline& cell_pipeline,
              const HighlightItem& item, const DrawPushConstants& pc) const;

    CellSetLayout m_cell_layout;
    Pipeline m_mask_pipeline;
    Pipeline m_fill_pipeline;
    Pipeline m_cell_mask_pipeline; // per-cell geometry (vertex pulling)
    Pipeline m_cell_fill_pipeline;
    Pipeline m_outline_pipeline;
};

} // namespace mesh_tools::viewer

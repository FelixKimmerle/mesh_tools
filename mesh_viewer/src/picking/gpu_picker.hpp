#pragma once

#include "picker.hpp"
#include "render/gpu_cells.hpp"
#include "vulkan/buffer.hpp"
#include "vulkan/image.hpp"
#include "vulkan/pipeline.hpp"

namespace mesh_tools::viewer
{

class VulkanContext;

// Picking by rendering ids ("color picking").
//
// The scene's surfaces are drawn into a 1x1 R32G32_UINT target, writing
// (draw item index + 1, face id) per fragment, with depth testing so the
// nearest face wins. A pick matrix (as gluPickMatrix) maps the clicked pixel
// to the whole 1x1 target, so only one pixel is ever rasterized and read back.
// Uses the same shrink as the vertex shaders, so exploded views pick correctly.
//
// The readback is synchronous (submit + wait) - fine for single clicks. For
// hover highlighting, render into a small region every frame and read the
// result a frame later instead of waiting.
class GpuPicker : public Picker
{
  public:
    explicit GpuPicker(const VulkanContext& ctx);
    ~GpuPicker() override;

    GpuPicker(const GpuPicker&) = delete;
    GpuPicker& operator=(const GpuPicker&) = delete;

    const char* name() const override
    {
        return "ID buffer (GPU)";
    }
    PickResult pick(const PickRequest& request) override;

  private:
    const VulkanContext& m_ctx;
    Image m_ids;   // 1x1 R32G32_UINT
    Image m_depth; // 1x1 D32
    Buffer m_readback;
    VkRenderPass m_pass = VK_NULL_HANDLE;
    VkFramebuffer m_framebuffer = VK_NULL_HANDLE;
    CellSetLayout m_cell_layout;
    Pipeline m_pipeline;
    Pipeline m_cell_pipeline; // per-cell geometry (vertex pulling)
};

} // namespace mesh_tools::viewer

#include "gpu_picker.hpp"

#include "platform/paths.hpp"
#include "render/camera.hpp"
#include "render/gpu_mesh.hpp"
#include "render/vertex_formats.hpp"
#include "vulkan/context.hpp"
#include "vulkan/vk_check.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>

namespace mesh_tools::viewer
{

namespace
{

constexpr VkFormat id_format = VK_FORMAT_R32G32_UINT;
constexpr VkFormat depth_format = VK_FORMAT_D32_SFLOAT;

// Must match the push_constant block in pick.vert / pick.frag.
struct PickPushConstants
{
    std::array<float, 16> place; // ToPicture::rows
    float depth_offset = 0.0f;
    float shrink = 1.0f;
    uint32_t object = 0;
};

// Position + cell center from the surface vertices (binding 0), face id (binding 1).
VertexInputLayout pick_vertex_layout()
{
    return {
        {{0, sizeof(SurfaceVertex), VK_VERTEX_INPUT_RATE_VERTEX}, {1, sizeof(uint32_t), VK_VERTEX_INPUT_RATE_VERTEX}},
        {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(SurfaceVertex, position)},
         {2, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(SurfaceVertex, center)},
         {4, 1, VK_FORMAT_R32_UINT, 0}}};
}

// The part of the view that the clicked pixel shows.
Frustum pixel_frustum(const Frustum& eye, const Eigen::Vector2f& pixel, const Eigen::Vector2f& viewport)
{
    const Eigen::Vector2f at = 2.0f * (pixel + Eigen::Vector2f::Constant(0.5f)).cwiseQuotient(viewport) -
                               Eigen::Vector2f::Ones(); // -1..1, y down
    Frustum f = eye;
    f.center += Eigen::Vector2f(at.x(), -at.y()).cwiseProduct(eye.half);
    f.half = eye.half.cwiseQuotient(viewport);
    return f;
}

} // namespace

GpuPicker::GpuPicker(const VulkanContext& ctx) : m_ctx(ctx), m_cell_layout(ctx)
{
    m_ids = Image(ctx, {1, 1, id_format, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
                        VK_SAMPLE_COUNT_1_BIT, VK_IMAGE_ASPECT_COLOR_BIT});
    m_depth = Image(ctx, {1, 1, depth_format, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, VK_SAMPLE_COUNT_1_BIT,
                          VK_IMAGE_ASPECT_DEPTH_BIT});
    m_readback = Buffer(ctx, 2 * sizeof(uint32_t), VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);

    VkAttachmentDescription attachments[2]{};
    attachments[0].format = id_format;
    attachments[0].samples = VK_SAMPLE_COUNT_1_BIT;
    attachments[0].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    attachments[0].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    attachments[0].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    attachments[0].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    attachments[0].initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    attachments[0].finalLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL; // ready for the copy
    attachments[1] = attachments[0];
    attachments[1].format = depth_format;
    attachments[1].storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    attachments[1].finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;

    const VkAttachmentReference color_ref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    const VkAttachmentReference depth_ref{1, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
    VkSubpassDescription subpass{};
    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachmentCount = 1;
    subpass.pColorAttachments = &color_ref;
    subpass.pDepthStencilAttachment = &depth_ref;

    // Make the color write visible to the transfer that copies the pixel out.
    VkSubpassDependency dep{};
    dep.srcSubpass = 0;
    dep.dstSubpass = VK_SUBPASS_EXTERNAL;
    dep.srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    dep.dstStageMask = VK_PIPELINE_STAGE_TRANSFER_BIT;
    dep.srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    dep.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;

    VkRenderPassCreateInfo info{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
    info.attachmentCount = 2;
    info.pAttachments = attachments;
    info.subpassCount = 1;
    info.pSubpasses = &subpass;
    info.dependencyCount = 1;
    info.pDependencies = &dep;
    VK_CHECK(vkCreateRenderPass(ctx.device(), &info, nullptr, &m_pass));

    const VkImageView views[2] = {m_ids.view(), m_depth.view()};
    VkFramebufferCreateInfo fb{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
    fb.renderPass = m_pass;
    fb.attachmentCount = 2;
    fb.pAttachments = views;
    fb.width = 1;
    fb.height = 1;
    fb.layers = 1;
    VK_CHECK(vkCreateFramebuffer(ctx.device(), &fb, nullptr, &m_framebuffer));

    m_pipeline = PipelineBuilder(ctx)
                     .shaders(shader_path("pick.vert.spv"), shader_path("pick.frag.spv"))
                     .vertex_input(pick_vertex_layout())
                     .depth(true, true, VK_COMPARE_OP_LESS)
                     .push_constant_size(sizeof(PickPushConstants))
                     .build(m_pass);
    m_cell_pipeline = PipelineBuilder(ctx)
                          .shaders(shader_path("cell_pick.vert.spv"), shader_path("pick.frag.spv"))
                          .descriptor_set_layout(m_cell_layout.handle())
                          .depth(true, true, VK_COMPARE_OP_LESS)
                          .push_constant_size(sizeof(PickPushConstants))
                          .build(m_pass);
}

GpuPicker::~GpuPicker()
{
    vkDestroyFramebuffer(m_ctx.device(), m_framebuffer, nullptr);
    vkDestroyRenderPass(m_ctx.device(), m_pass, nullptr);
}

PickResult GpuPicker::pick(const PickRequest& req)
{
    const auto start = std::chrono::steady_clock::now();
    PickResult result;

    const Frustum eye =
        pixel_frustum(req.camera->frustum(req.viewport.x() / req.viewport.y()), req.pixel, req.viewport);

    m_ctx.immediate_submit([&](VkCommandBuffer cb) {
        VkClearValue clear[2]{};
        clear[0].color.uint32[0] = 0; // 0 = nothing hit
        clear[1].depthStencil = {1.0f, 0};
        VkRenderPassBeginInfo begin{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
        begin.renderPass = m_pass;
        begin.framebuffer = m_framebuffer;
        begin.renderArea.extent = {1, 1};
        begin.clearValueCount = 2;
        begin.pClearValues = clear;
        vkCmdBeginRenderPass(cb, &begin, VK_SUBPASS_CONTENTS_INLINE);

        const VkViewport viewport{0.0f, 0.0f, 1.0f, 1.0f, 0.0f, 1.0f};
        const VkRect2D scissor{{0, 0}, {1, 1}};
        vkCmdSetViewport(cb, 0, 1, &viewport);
        vkCmdSetScissor(cb, 0, 1, &scissor);

        for (size_t i = 0; i < req.items.size(); ++i)
        {
            const DrawItem& item = req.items[i];
            const Pipeline& pipeline = item.cells ? m_cell_pipeline : m_pipeline;
            pipeline.bind(cb);
            PickPushConstants pc{};
            const ToPicture place = eye.to_picture(item.model);
            pc.place = place.rows;
            pc.depth_offset = place.depth_offset;
            pc.shrink = req.shrink;
            pc.object = static_cast<uint32_t>(i + 1);
            pipeline.push_constants(cb, pc);
            if (item.cells)
            {
                item.cells->draw_surface(cb, pipeline.layout(), 0, item.visible_blocks);
            }
            else if (item.mesh)
            {
                item.mesh->draw_surface_ids(cb, item.visible_blocks);
            }
        }
        vkCmdEndRenderPass(cb);

        VkBufferImageCopy copy{};
        copy.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        copy.imageSubresource.layerCount = 1;
        copy.imageExtent = {1, 1, 1};
        vkCmdCopyImageToBuffer(cb, m_ids.handle(), VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, m_readback.handle(), 1, &copy);
    });

    uint32_t ids[2] = {0, 0};
    m_readback.read(ids, sizeof(ids));
    if (ids[0] > 0 && ids[0] <= req.items.size())
    {
        const DrawItem& item = req.items[ids[0] - 1];
        if (item.faces && ids[1] < item.faces->face_count())
        {
            const proc::CellRef cell = item.faces->face_cell(ids[1]);
            result.hit = PickHit{item.object, cell.block, cell.cell};
        }
    }

    result.milliseconds = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    return result;
}

} // namespace mesh_tools::viewer

#include "image_frame.hpp"

#include "context.hpp"
#include "vk_check.hpp"

#include <imgui_impl_vulkan.h>

#include <utility>

namespace mesh_tools::viewer
{

ImageFrame::ImageFrame(const VulkanContext& ctx) : m_ctx(ctx)
{
    VkAttachmentDescription color{};
    color.format = format;
    color.samples = VK_SAMPLE_COUNT_1_BIT;
    color.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    color.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    color.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    color.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    color.finalLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL; // read back right after

    const VkAttachmentReference color_ref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    VkSubpassDescription subpass{};
    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachmentCount = 1;
    subpass.pColorAttachments = &color_ref;

    // 0: the image of the last render() was copied out before it is cleared again.
    // 1: the result is complete before the copy to the readback buffer.
    VkSubpassDependency deps[2]{};
    deps[0].srcSubpass = VK_SUBPASS_EXTERNAL;
    deps[0].dstSubpass = 0;
    deps[0].srcStageMask = VK_PIPELINE_STAGE_TRANSFER_BIT;
    deps[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    deps[0].srcAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
    deps[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    deps[1].srcSubpass = 0;
    deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
    deps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    deps[1].dstStageMask = VK_PIPELINE_STAGE_TRANSFER_BIT;
    deps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    deps[1].dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;

    VkRenderPassCreateInfo info{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
    info.attachmentCount = 1;
    info.pAttachments = &color;
    info.subpassCount = 1;
    info.pSubpasses = &subpass;
    info.dependencyCount = 2;
    info.pDependencies = deps;
    VK_CHECK(vkCreateRenderPass(m_ctx.device(), &info, nullptr, &m_render_pass));
}

ImageFrame::~ImageFrame()
{
    m_ctx.wait_idle();
    if (m_framebuffer)
    {
        vkDestroyFramebuffer(m_ctx.device(), m_framebuffer, nullptr);
    }
    vkDestroyRenderPass(m_ctx.device(), m_render_pass, nullptr);
}

void ImageFrame::resize(uint32_t width, uint32_t height)
{
    if (width == m_width && height == m_height && m_framebuffer)
    {
        return;
    }
    m_ctx.wait_idle();
    if (m_framebuffer)
    {
        vkDestroyFramebuffer(m_ctx.device(), m_framebuffer, nullptr);
        m_framebuffer = VK_NULL_HANDLE;
    }
    m_width = width;
    m_height = height;
    m_color = Image(m_ctx, {width, height, format,
                            VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
                            VK_SAMPLE_COUNT_1_BIT, VK_IMAGE_ASPECT_COLOR_BIT});
    const VkImageView view = m_color.view();
    VkFramebufferCreateInfo fb{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
    fb.renderPass = m_render_pass;
    fb.attachmentCount = 1;
    fb.pAttachments = &view;
    fb.width = width;
    fb.height = height;
    fb.layers = 1;
    VK_CHECK(vkCreateFramebuffer(m_ctx.device(), &fb, nullptr, &m_framebuffer));
    m_readback = Buffer(m_ctx, VkDeviceSize(width) * height * 4, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
}

RgbaImage ImageFrame::render(uint32_t width, uint32_t height, ImDrawData* draw_data,
                             const std::function<void(VkCommandBuffer)>& before, const std::array<float, 4>& clear)
{
    resize(width, height);
    m_ctx.immediate_submit([&](VkCommandBuffer cb) {
        if (before)
        {
            before(cb);
        }
        VkClearValue clear_value{};
        clear_value.color = {{clear[0], clear[1], clear[2], clear[3]}};
        VkRenderPassBeginInfo begin{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
        begin.renderPass = m_render_pass;
        begin.framebuffer = m_framebuffer;
        begin.renderArea.extent = {width, height};
        begin.clearValueCount = 1;
        begin.pClearValues = &clear_value;
        vkCmdBeginRenderPass(cb, &begin, VK_SUBPASS_CONTENTS_INLINE);
        if (draw_data)
        {
            ImGui_ImplVulkan_RenderDrawData(draw_data, cb);
        }
        vkCmdEndRenderPass(cb);

        VkBufferImageCopy copy{};
        copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        copy.imageExtent = {width, height, 1};
        vkCmdCopyImageToBuffer(cb, m_color.handle(), VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, m_readback.handle(), 1,
                               &copy);
        VkBufferMemoryBarrier barrier{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER};
        barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        barrier.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
        barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        barrier.buffer = m_readback.handle();
        barrier.size = VK_WHOLE_SIZE;
        vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT, 0, 0, nullptr, 1,
                             &barrier, 0, nullptr);
    });

    RgbaImage out;
    out.width = width;
    out.height = height;
    out.rgba.resize(size_t(width) * height * 4);
    m_readback.read(out.rgba.data(), out.rgba.size());
    for (size_t i = 0; i < out.rgba.size(); i += 4)
    {
        std::swap(out.rgba[i], out.rgba[i + 2]); // BGRA -> RGBA
    }
    return out;
}

} // namespace mesh_tools::viewer

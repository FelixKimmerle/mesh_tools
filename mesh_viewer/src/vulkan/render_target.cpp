#include "render_target.hpp"

#include "buffer.hpp"
#include "context.hpp"
#include "vk_check.hpp"

#include <imgui_impl_vulkan.h>

#include <vector>

namespace mesh_tools::viewer
{

RenderTarget::RenderTarget(const VulkanContext& ctx, const RenderTargetDesc& desc)
    : m_ctx(ctx), m_desc(desc), m_samples(ctx.max_usable_samples(desc.samples))
{
    create_render_pass();
}

RenderTarget::~RenderTarget()
{
    destroy_attachments();
    if (m_render_pass)
        vkDestroyRenderPass(m_ctx.device(), m_render_pass, nullptr);
}

void RenderTarget::create_render_pass()
{
    const bool msaa = m_samples != VK_SAMPLE_COUNT_1_BIT;

    VkAttachmentDescription color{};
    color.format = m_desc.color_format;
    color.samples = m_samples;
    color.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    // With MSAA only the resolved result is needed.
    color.storeOp = msaa ? VK_ATTACHMENT_STORE_OP_DONT_CARE : VK_ATTACHMENT_STORE_OP_STORE;
    color.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    color.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    color.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    color.finalLayout = msaa ? VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL : VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

    VkAttachmentDescription depth{};
    depth.format = m_desc.depth_format;
    depth.samples = m_samples;
    depth.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    depth.storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    depth.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    depth.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    depth.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    depth.finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;

    VkAttachmentDescription resolve{};
    resolve.format = m_desc.color_format;
    resolve.samples = VK_SAMPLE_COUNT_1_BIT;
    resolve.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    resolve.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    resolve.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    resolve.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    resolve.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    resolve.finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

    const VkAttachmentReference color_ref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    const VkAttachmentReference depth_ref{1, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
    const VkAttachmentReference resolve_ref{2, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};

    VkSubpassDescription subpass{};
    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachmentCount = 1;
    subpass.pColorAttachments = &color_ref;
    subpass.pDepthStencilAttachment = &depth_ref;
    subpass.pResolveAttachments = msaa ? &resolve_ref : nullptr; // hardware resolve

    // 0: wait for the previous frame's ImGui pass to finish sampling the image
    //    before we write it again (the target is shared by all frames in flight).
    // 1: make the result visible to the ImGui fragment shader of this frame.
    VkSubpassDependency deps[2]{};
    deps[0].srcSubpass = VK_SUBPASS_EXTERNAL;
    deps[0].dstSubpass = 0;
    deps[0].srcStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT |
                           VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
    deps[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
    deps[0].srcAccessMask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    deps[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT |
                            VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT;
    deps[1].srcSubpass = 0;
    deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
    deps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    deps[1].dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    deps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    deps[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;

    const VkAttachmentDescription attachments[] = {color, depth, resolve};
    VkRenderPassCreateInfo info{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
    info.attachmentCount = msaa ? 3 : 2;
    info.pAttachments = attachments;
    info.subpassCount = 1;
    info.pSubpasses = &subpass;
    info.dependencyCount = 2;
    info.pDependencies = deps;
    VK_CHECK(vkCreateRenderPass(m_ctx.device(), &info, nullptr, &m_render_pass));
}

bool RenderTarget::resize(uint32_t width, uint32_t height)
{
    if (width == 0 || height == 0 || (width == m_width && height == m_height && valid()))
        return false;

    m_ctx.wait_idle();
    destroy_attachments();
    m_width = width;
    m_height = height;

    const bool msaa = m_samples != VK_SAMPLE_COUNT_1_BIT;
    const VkImageUsageFlags color_usage =
        VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
        (msaa ? VkImageUsageFlags(0) : VkImageUsageFlags(VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT));

    m_color = Image(m_ctx, {width, height, m_desc.color_format, color_usage, m_samples, VK_IMAGE_ASPECT_COLOR_BIT});
    m_depth = Image(m_ctx, {width, height, m_desc.depth_format, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, m_samples,
                            VK_IMAGE_ASPECT_DEPTH_BIT});
    if (msaa)
        m_resolve = Image(
            m_ctx, {width, height, m_desc.color_format,
                    VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
                    VK_SAMPLE_COUNT_1_BIT, VK_IMAGE_ASPECT_COLOR_BIT});

    std::vector<VkImageView> views = {m_color.view(), m_depth.view()};
    if (msaa)
        views.push_back(m_resolve.view());

    VkFramebufferCreateInfo fb{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
    fb.renderPass = m_render_pass;
    fb.attachmentCount = static_cast<uint32_t>(views.size());
    fb.pAttachments = views.data();
    fb.width = width;
    fb.height = height;
    fb.layers = 1;
    VK_CHECK(vkCreateFramebuffer(m_ctx.device(), &fb, nullptr, &m_framebuffer));

    const VkImageView displayed = msaa ? m_resolve.view() : m_color.view();
    m_texture = ImGui_ImplVulkan_AddTexture(displayed, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    return true;
}

void RenderTarget::destroy_attachments()
{
    if (m_texture)
        ImGui_ImplVulkan_RemoveTexture(m_texture);
    if (m_framebuffer)
        vkDestroyFramebuffer(m_ctx.device(), m_framebuffer, nullptr);
    m_texture = VK_NULL_HANDLE;
    m_framebuffer = VK_NULL_HANDLE;
    m_color = {};
    m_depth = {};
    m_resolve = {};
}

void RenderTarget::begin(VkCommandBuffer cb, const std::array<float, 4>& clear_color) const
{
    VkClearValue clear[3]{};
    clear[0].color = {{clear_color[0], clear_color[1], clear_color[2], clear_color[3]}};
    clear[1].depthStencil = {1.0f, 0};
    clear[2].color = clear[0].color;

    VkRenderPassBeginInfo info{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
    info.renderPass = m_render_pass;
    info.framebuffer = m_framebuffer;
    info.renderArea.extent = {m_width, m_height};
    info.clearValueCount = m_samples != VK_SAMPLE_COUNT_1_BIT ? 3 : 2;
    info.pClearValues = clear;
    vkCmdBeginRenderPass(cb, &info, VK_SUBPASS_CONTENTS_INLINE);

    const VkViewport viewport{0.0f, 0.0f, float(m_width), float(m_height), 0.0f, 1.0f};
    const VkRect2D scissor{{0, 0}, {m_width, m_height}};
    vkCmdSetViewport(cb, 0, 1, &viewport);
    vkCmdSetScissor(cb, 0, 1, &scissor);
}

void RenderTarget::end(VkCommandBuffer cb) const
{
    vkCmdEndRenderPass(cb);
}

std::vector<uint8_t> RenderTarget::read_pixels() const
{
    if (!valid())
        return {};
    const VkDeviceSize size = VkDeviceSize(m_width) * m_height * 4;
    Buffer staging(m_ctx, size, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                   VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
    const VkImage image = (m_samples != VK_SAMPLE_COUNT_1_BIT ? m_resolve : m_color).handle();
    m_ctx.wait_idle();
    m_ctx.immediate_submit([&](VkCommandBuffer cb) {
        auto barrier = [&](VkImageLayout from, VkImageLayout to, VkAccessFlags src, VkAccessFlags dst) {
            VkImageMemoryBarrier b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
            b.oldLayout = from;
            b.newLayout = to;
            b.srcAccessMask = src;
            b.dstAccessMask = dst;
            b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            b.image = image;
            b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
            vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, 0, 0,
                                 nullptr, 0, nullptr, 1, &b);
        };
        barrier(VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                VK_ACCESS_SHADER_READ_BIT, VK_ACCESS_TRANSFER_READ_BIT);
        VkBufferImageCopy copy{};
        copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        copy.imageExtent = {m_width, m_height, 1};
        vkCmdCopyImageToBuffer(cb, image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, staging.handle(), 1, &copy);
        barrier(VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                VK_ACCESS_TRANSFER_READ_BIT, VK_ACCESS_SHADER_READ_BIT);
    });
    std::vector<uint8_t> pixels(size);
    staging.read(pixels.data(), size);
    return pixels;
}

} // namespace mesh_tools::viewer

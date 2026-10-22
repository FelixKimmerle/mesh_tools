#include "selection_renderer.hpp"

#include "gpu_mesh.hpp"
#include "platform/paths.hpp"
#include "vertex_formats.hpp"
#include "vulkan/context.hpp"
#include "vulkan/vk_check.hpp"

#include <algorithm>

namespace mesh_tools::viewer
{

namespace
{
constexpr VkFormat mask_format = VK_FORMAT_R8_UNORM;

DrawPushConstants make_push(const Eigen::Matrix4f& mvp, float shrink)
{
    DrawPushConstants pc{};
    std::copy_n(mvp.data(), 16, pc.mvp.begin());
    pc.params = {shrink, 0.0f, 0.0f, 0.0f};
    return pc;
}
} // namespace

SelectionRenderer::SelectionRenderer(const VulkanContext& ctx, VkRenderPass main_pass,
                                     VkSampleCountFlagBits main_samples)
    : m_ctx(ctx)
{
    create_mask_pass();
    create_descriptors();

    m_mask_pipeline = PipelineBuilder(ctx)
                          .shaders(shader_path("highlight.vert.spv"), shader_path("mask.frag.spv"))
                          .vertex_input(surface_vertex_layout())
                          .depth(false, false)
                          .push_constant_size(sizeof(DrawPushConstants))
                          .build(m_mask_pass);

    // Same depth bias as the surface pipeline, so the fill lands exactly on the surface.
    m_fill_pipeline = PipelineBuilder(ctx)
                          .shaders(shader_path("highlight.vert.spv"), shader_path("highlight.frag.spv"))
                          .vertex_input(surface_vertex_layout())
                          .depth(true, false, VK_COMPARE_OP_LESS_OR_EQUAL)
                          .depth_bias(1.25f, 1.75f)
                          .alpha_blending(true)
                          .samples(main_samples)
                          .push_constant_size(sizeof(DrawPushConstants))
                          .build(main_pass);

    m_outline_pipeline = PipelineBuilder(ctx)
                             .shaders(shader_path("fullscreen.vert.spv"), shader_path("outline.frag.spv"))
                             .depth(false, false)
                             .alpha_blending(true)
                             .samples(main_samples)
                             .push_constant_size(sizeof(DrawPushConstants))
                             .descriptor_set_layout(m_set_layout)
                             .build(main_pass);
}

SelectionRenderer::~SelectionRenderer()
{
    const VkDevice device = m_ctx.device();
    if (m_mask_framebuffer)
        vkDestroyFramebuffer(device, m_mask_framebuffer, nullptr);
    vkDestroyDescriptorPool(device, m_pool, nullptr); // frees m_set
    vkDestroyDescriptorSetLayout(device, m_set_layout, nullptr);
    vkDestroySampler(device, m_sampler, nullptr);
    vkDestroyRenderPass(device, m_mask_pass, nullptr);
}

void SelectionRenderer::create_mask_pass()
{
    VkAttachmentDescription mask{};
    mask.format = mask_format;
    mask.samples = VK_SAMPLE_COUNT_1_BIT;
    mask.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    mask.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    mask.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    mask.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    mask.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    mask.finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

    const VkAttachmentReference ref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    VkSubpassDescription subpass{};
    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachmentCount = 1;
    subpass.pColorAttachments = &ref;

    // 0: previous frame's outline pass must finish reading before we overwrite the mask.
    // 1: this frame's outline pass reads what we wrote.
    VkSubpassDependency deps[2]{};
    deps[0].srcSubpass = VK_SUBPASS_EXTERNAL;
    deps[0].dstSubpass = 0;
    deps[0].srcStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    deps[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    deps[0].srcAccessMask = 0;
    deps[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    deps[1].srcSubpass = 0;
    deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
    deps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    deps[1].dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    deps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    deps[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;

    VkRenderPassCreateInfo info{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
    info.attachmentCount = 1;
    info.pAttachments = &mask;
    info.subpassCount = 1;
    info.pSubpasses = &subpass;
    info.dependencyCount = 2;
    info.pDependencies = deps;
    VK_CHECK(vkCreateRenderPass(m_ctx.device(), &info, nullptr, &m_mask_pass));
}

void SelectionRenderer::create_descriptors()
{
    const VkDevice device = m_ctx.device();

    VkSamplerCreateInfo sampler{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sampler.magFilter = VK_FILTER_NEAREST;
    sampler.minFilter = VK_FILTER_NEAREST;
    sampler.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler.maxLod = 0.0f;
    VK_CHECK(vkCreateSampler(device, &sampler, nullptr, &m_sampler));

    VkDescriptorSetLayoutBinding binding{};
    binding.binding = 0;
    binding.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    binding.descriptorCount = 1;
    binding.stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    VkDescriptorSetLayoutCreateInfo layout{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    layout.bindingCount = 1;
    layout.pBindings = &binding;
    VK_CHECK(vkCreateDescriptorSetLayout(device, &layout, nullptr, &m_set_layout));

    const VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1};
    VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets = 1;
    pool.poolSizeCount = 1;
    pool.pPoolSizes = &size;
    VK_CHECK(vkCreateDescriptorPool(device, &pool, nullptr, &m_pool));

    VkDescriptorSetAllocateInfo alloc{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    alloc.descriptorPool = m_pool;
    alloc.descriptorSetCount = 1;
    alloc.pSetLayouts = &m_set_layout;
    VK_CHECK(vkAllocateDescriptorSets(device, &alloc, &m_set));
}

void SelectionRenderer::resize(uint32_t width, uint32_t height)
{
    if (width == 0 || height == 0 || (width == m_width && height == m_height))
        return;
    m_ctx.wait_idle(); // the descriptor set and mask may be in use by frames in flight
    if (m_mask_framebuffer)
        vkDestroyFramebuffer(m_ctx.device(), m_mask_framebuffer, nullptr);
    m_width = width;
    m_height = height;

    m_mask = Image(m_ctx, {width, height, mask_format, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                           VK_SAMPLE_COUNT_1_BIT, VK_IMAGE_ASPECT_COLOR_BIT});

    const VkImageView view = m_mask.view();
    VkFramebufferCreateInfo fb{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
    fb.renderPass = m_mask_pass;
    fb.attachmentCount = 1;
    fb.pAttachments = &view;
    fb.width = width;
    fb.height = height;
    fb.layers = 1;
    VK_CHECK(vkCreateFramebuffer(m_ctx.device(), &fb, nullptr, &m_mask_framebuffer));

    const VkDescriptorImageInfo image{m_sampler, view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstSet = m_set;
    write.dstBinding = 0;
    write.descriptorCount = 1;
    write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    write.pImageInfo = &image;
    vkUpdateDescriptorSets(m_ctx.device(), 1, &write, 0, nullptr);
}

void SelectionRenderer::record_mask(VkCommandBuffer cb, const Eigen::Matrix4f& view_proj,
                                    std::span<const HighlightItem> items, float shrink) const
{
    if (items.empty() || !m_mask_framebuffer)
        return;

    VkClearValue clear{};
    VkRenderPassBeginInfo info{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
    info.renderPass = m_mask_pass;
    info.framebuffer = m_mask_framebuffer;
    info.renderArea.extent = {m_width, m_height};
    info.clearValueCount = 1;
    info.pClearValues = &clear;
    vkCmdBeginRenderPass(cb, &info, VK_SUBPASS_CONTENTS_INLINE);

    const VkViewport viewport{0.0f, 0.0f, float(m_width), float(m_height), 0.0f, 1.0f};
    const VkRect2D scissor{{0, 0}, {m_width, m_height}};
    vkCmdSetViewport(cb, 0, 1, &viewport);
    vkCmdSetScissor(cb, 0, 1, &scissor);

    m_mask_pipeline.bind(cb);
    for (const auto& item : items)
    {
        m_mask_pipeline.push_constants(cb, make_push(view_proj * item.model, shrink));
        item.mesh->draw_surface_range(cb, item.first_index, item.index_count);
    }
    vkCmdEndRenderPass(cb);
}

void SelectionRenderer::record_overlay(VkCommandBuffer cb, const Eigen::Matrix4f& view_proj,
                                       std::span<const HighlightItem> items, float shrink,
                                       const HighlightStyle& style) const
{
    if (items.empty() || !m_mask_framebuffer)
        return;

    // 1. Translucent fill of the visible part.
    m_fill_pipeline.bind(cb);
    for (const auto& item : items)
    {
        DrawPushConstants pc = make_push(view_proj * item.model, shrink);
        pc.color = {style.color[0], style.color[1], style.color[2], style.fill_alpha};
        m_fill_pipeline.push_constants(cb, pc);
        item.mesh->draw_surface_range(cb, item.first_index, item.index_count);
    }

    // 2. Screen-space outline from the mask (full-screen triangle).
    m_outline_pipeline.bind(cb);
    vkCmdBindDescriptorSets(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, m_outline_pipeline.layout(), 0, 1, &m_set, 0, nullptr);
    DrawPushConstants pc{};
    pc.color = style.color;
    pc.params = {std::clamp(style.outline_width, 1.0f, 8.0f), 0.0f, 0.0f, 0.0f};
    m_outline_pipeline.push_constants(cb, pc);
    vkCmdDraw(cb, 3, 1, 0, 0);
}

} // namespace mesh_tools::viewer

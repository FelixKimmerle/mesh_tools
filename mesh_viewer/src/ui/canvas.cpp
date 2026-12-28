#include "canvas.hpp"

#include "vulkan/context.hpp"
#include "vulkan/vk_check.hpp"

#include <imgui.h>
#include <imgui_impl_vulkan.h>
#include <implot.h>

#include <algorithm>
#include <cfloat>

namespace mesh_tools::viewer
{

namespace
{
constexpr VkFormat format = VK_FORMAT_R8G8B8A8_UNORM; // display values, like the 3D view
}

Canvas::Canvas(const VulkanContext& ctx, uint32_t width, uint32_t height, float scale)
    : m_ctx(ctx), m_width(width), m_height(height),
      m_image(ctx, {width, height, format, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT}),
      m_texture(ctx, VK_FILTER_LINEAR)
{
    VkAttachmentDescription color{};
    color.format = format;
    color.samples = VK_SAMPLE_COUNT_1_BIT;
    color.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    color.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    color.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    color.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    color.finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    const VkAttachmentReference color_ref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    VkSubpassDescription subpass{};
    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachmentCount = 1;
    subpass.pColorAttachments = &color_ref;
    // Frames before this one have read it, the passes after it do.
    VkSubpassDependency deps[2]{};
    deps[0].srcSubpass = VK_SUBPASS_EXTERNAL;
    deps[0].dstSubpass = 0;
    deps[0].srcStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    deps[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    deps[0].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    deps[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    deps[1].srcSubpass = 0;
    deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
    deps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    deps[1].dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    deps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    deps[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    VkRenderPassCreateInfo pass{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
    pass.attachmentCount = 1;
    pass.pAttachments = &color;
    pass.subpassCount = 1;
    pass.pSubpasses = &subpass;
    pass.dependencyCount = 2;
    pass.pDependencies = deps;
    VK_CHECK(vkCreateRenderPass(ctx.device(), &pass, nullptr, &m_render_pass));

    const VkImageView view = m_image.view();
    VkFramebufferCreateInfo fb{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
    fb.renderPass = m_render_pass;
    fb.attachmentCount = 1;
    fb.pAttachments = &view;
    fb.width = width;
    fb.height = height;
    fb.layers = 1;
    VK_CHECK(vkCreateFramebuffer(ctx.device(), &fb, nullptr, &m_framebuffer));
    m_texture.set_image(view);

    ImGuiContext* const before = ImGui::GetCurrentContext();
    ImPlotContext* const plot_before = ImPlot::GetCurrentContext();
    m_imgui = std::make_unique<ImGuiLayer>(ctx, m_render_pass, scale);
    ImGui::GetIO().ConfigFlags &= ~(ImGuiConfigFlags_NavEnableKeyboard | ImGuiConfigFlags_NavEnableGamepad);
    ImGui::SetCurrentContext(before);
    ImPlot::SetCurrentContext(plot_before);
}

Canvas::~Canvas()
{
    m_ctx.wait_idle();
    ImGuiContext* const before = ImGui::GetCurrentContext();
    ImPlotContext* const plot_before = ImPlot::GetCurrentContext();
    m_imgui.reset();
    ImGui::SetCurrentContext(before);
    ImPlot::SetCurrentContext(plot_before);
    vkDestroyFramebuffer(m_ctx.device(), m_framebuffer, nullptr);
    vkDestroyRenderPass(m_ctx.device(), m_render_pass, nullptr);
}

void Canvas::set_mouse(const std::optional<ImVec2>& at, bool pressed, float wheel)
{
    ImGuiContext* const before = ImGui::GetCurrentContext();
    ImPlotContext* const plot_before = ImPlot::GetCurrentContext();
    m_imgui->make_current();
    ImGuiIO& io = ImGui::GetIO();
    io.AddMousePosEvent(at ? at->x : -FLT_MAX, at ? at->y : -FLT_MAX);
    io.AddMouseButtonEvent(ImGuiMouseButton_Left, at && pressed);
    if (at && wheel != 0.0f)
    {
        io.AddMouseWheelEvent(0.0f, wheel);
    }
    ImGui::SetCurrentContext(before);
    ImPlot::SetCurrentContext(plot_before);
}

void Canvas::begin(double dt)
{
    m_context_before = ImGui::GetCurrentContext();
    m_plot_context_before = ImPlot::GetCurrentContext();
    m_imgui->begin_offscreen_frame(width(), height(), std::max(static_cast<float>(dt), 1e-4f));
}

void Canvas::end()
{
    m_drawing = m_imgui->end_frame();
    ImGui::SetCurrentContext(m_context_before);
    ImPlot::SetCurrentContext(m_plot_context_before);
}

void Canvas::record(VkCommandBuffer cb)
{
    if (!m_drawing)
    {
        return;
    }
    ImGuiContext* const before = ImGui::GetCurrentContext();
    ImPlotContext* const plot_before = ImPlot::GetCurrentContext();
    m_imgui->make_current();
    const VkClearValue clear{}; // transparent
    VkRenderPassBeginInfo begin{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
    begin.renderPass = m_render_pass;
    begin.framebuffer = m_framebuffer;
    begin.renderArea.extent = {m_width, m_height};
    begin.clearValueCount = 1;
    begin.pClearValues = &clear;
    vkCmdBeginRenderPass(cb, &begin, VK_SUBPASS_CONTENTS_INLINE);
    ImGui_ImplVulkan_RenderDrawData(m_drawing, cb);
    vkCmdEndRenderPass(cb);
    m_drawing = nullptr;
    ImGui::SetCurrentContext(before);
    ImPlot::SetCurrentContext(plot_before);
}

} // namespace mesh_tools::viewer

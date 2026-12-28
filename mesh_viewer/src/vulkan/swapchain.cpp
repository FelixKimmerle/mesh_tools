#include "swapchain.hpp"

#include "context.hpp"
#include "vk_check.hpp"

#include <imgui_impl_vulkan.h>

#include <algorithm>
#include <stdexcept>

// #define APP_USE_UNLIMITED_FRAME_RATE

namespace mesh_tools::viewer
{

Swapchain::Swapchain(const VulkanContext& ctx, VkSurfaceKHR surface, int width, int height)
    : m_ctx(ctx), m_surface(surface)
{
    if (!ctx.swapchain_support())
    {
        throw std::runtime_error("The Vulkan device cannot present to a window (no VK_KHR_swapchain).");
    }
    VkBool32 supported = VK_FALSE;
    vkGetPhysicalDeviceSurfaceSupportKHR(ctx.physical_device(), ctx.queue_family(), surface, &supported);
    if (supported != VK_TRUE)
    {
        vkDestroySurfaceKHR(ctx.instance(), surface, ctx.allocator());
        throw std::runtime_error("The selected GPU queue cannot present to this window (no WSI support).");
    }

    choose_surface_format();
    create_render_pass();
    create_frames();
    create_swapchain(static_cast<uint32_t>(std::max(width, 1)), static_cast<uint32_t>(std::max(height, 1)));
}

Swapchain::~Swapchain()
{
    const VkDevice device = m_ctx.device();
    vkDeviceWaitIdle(device);
    destroy_swapchain_resources();
    if (m_swapchain)
    {
        vkDestroySwapchainKHR(device, m_swapchain, m_ctx.allocator());
    }
    for (auto& f : m_frames)
    {
        vkDestroySemaphore(device, f.image_acquired, m_ctx.allocator());
        vkDestroyFence(device, f.in_flight, m_ctx.allocator());
        vkDestroyCommandPool(device, f.pool, m_ctx.allocator()); // frees the command buffer
    }
    vkDestroyRenderPass(device, m_render_pass, m_ctx.allocator());
    vkDestroySurfaceKHR(m_ctx.instance(), m_surface, m_ctx.allocator());
}

void Swapchain::choose_surface_format()
{
    const VkPhysicalDevice pd = m_ctx.physical_device();
    uint32_t count = 0;
    vkGetPhysicalDeviceSurfaceFormatsKHR(pd, m_surface, &count, nullptr);
    std::vector<VkSurfaceFormatKHR> formats(count);
    vkGetPhysicalDeviceSurfaceFormatsKHR(pd, m_surface, &count, formats.data());
    if (formats.empty())
    {
        throw std::runtime_error("The window surface reports no formats.");
    }

    // UNORM formats: ImGui colors are authored in sRGB space already.
    const VkFormat preferred[] = {VK_FORMAT_B8G8R8A8_UNORM, VK_FORMAT_R8G8B8A8_UNORM, VK_FORMAT_B8G8R8_UNORM,
                                  VK_FORMAT_R8G8B8_UNORM};
    m_format = formats.front();
    for (VkFormat want : preferred)
    {
        const auto it = std::ranges::find_if(formats, [want](const VkSurfaceFormatKHR& f) {
            return f.format == want && f.colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR;
        });
        if (it != formats.end())
        {
            m_format = *it;
            break;
        }
    }

    vkGetPhysicalDeviceSurfacePresentModesKHR(pd, m_surface, &count, nullptr);
    m_present_modes.resize(count);
    vkGetPhysicalDeviceSurfacePresentModesKHR(pd, m_surface, &count, m_present_modes.data());
    m_vsync = true;
    m_present_mode = VK_PRESENT_MODE_FIFO_KHR; // always available, vsync
#ifdef APP_USE_UNLIMITED_FRAME_RATE
    m_vsync = false;
    for (VkPresentModeKHR want : {VK_PRESENT_MODE_MAILBOX_KHR, VK_PRESENT_MODE_IMMEDIATE_KHR})
    {
        if (std::ranges::find(m_present_modes, want) != m_present_modes.end())
        {
            m_present_mode = want;
            break;
        }
    }
#endif
}

void Swapchain::set_vsync(bool enabled)
{
    m_vsync = enabled;
    VkPresentModeKHR target = VK_PRESENT_MODE_FIFO_KHR;
    if (!enabled)
    {
        for (VkPresentModeKHR want : {VK_PRESENT_MODE_MAILBOX_KHR, VK_PRESENT_MODE_IMMEDIATE_KHR})
        {
            if (std::ranges::find(m_present_modes, want) != m_present_modes.end())
            {
                target = want;
                break;
            }
        }
    }
    if (target == m_present_mode)
    {
        return;
    }
    m_present_mode = target;
    if (m_swapchain != VK_NULL_HANDLE && m_extent.width > 0 && m_extent.height > 0)
    {
        VK_CHECK(vkDeviceWaitIdle(m_ctx.device()));
        create_swapchain(m_extent.width, m_extent.height);
    }
}

void Swapchain::create_render_pass()
{
    VkAttachmentDescription color{};
    color.format = m_format.format;
    color.samples = VK_SAMPLE_COUNT_1_BIT;
    color.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    color.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    color.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    color.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED; // contents are cleared anyway
    color.finalLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;

    const VkAttachmentReference ref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    VkSubpassDescription subpass{};
    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachmentCount = 1;
    subpass.pColorAttachments = &ref;

    // The layout transition must wait until the acquire semaphore (waited at
    // COLOR_ATTACHMENT_OUTPUT) has been signaled.
    VkSubpassDependency dep{};
    dep.srcSubpass = VK_SUBPASS_EXTERNAL;
    dep.dstSubpass = 0;
    dep.srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    dep.dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    dep.srcAccessMask = 0;
    dep.dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;

    VkRenderPassCreateInfo info{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
    info.attachmentCount = 1;
    info.pAttachments = &color;
    info.subpassCount = 1;
    info.pSubpasses = &subpass;
    info.dependencyCount = 1;
    info.pDependencies = &dep;
    VK_CHECK(vkCreateRenderPass(m_ctx.device(), &info, m_ctx.allocator(), &m_render_pass));
}

void Swapchain::create_frames()
{
    const VkDevice device = m_ctx.device();
    for (auto& f : m_frames)
    {
        VkCommandPoolCreateInfo pool{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
        pool.flags = VK_COMMAND_POOL_CREATE_TRANSIENT_BIT;
        pool.queueFamilyIndex = m_ctx.queue_family();
        VK_CHECK(vkCreateCommandPool(device, &pool, m_ctx.allocator(), &f.pool));

        VkCommandBufferAllocateInfo alloc{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
        alloc.commandPool = f.pool;
        alloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        alloc.commandBufferCount = 1;
        VK_CHECK(vkAllocateCommandBuffers(device, &alloc, &f.cb));

        VkFenceCreateInfo fence{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
        fence.flags = VK_FENCE_CREATE_SIGNALED_BIT; // first wait returns immediately
        VK_CHECK(vkCreateFence(device, &fence, m_ctx.allocator(), &f.in_flight));

        VkSemaphoreCreateInfo sem{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
        VK_CHECK(vkCreateSemaphore(device, &sem, m_ctx.allocator(), &f.image_acquired));
    }
}

void Swapchain::create_swapchain(uint32_t width, uint32_t height)
{
    const VkDevice device = m_ctx.device();
    VkSurfaceCapabilitiesKHR caps;
    VK_CHECK(vkGetPhysicalDeviceSurfaceCapabilitiesKHR(m_ctx.physical_device(), m_surface, &caps));

    if (caps.currentExtent.width != UINT32_MAX)
    {
        m_extent = caps.currentExtent; // the surface dictates the size
    }
    else
    {
        m_extent = {std::clamp(width, caps.minImageExtent.width, caps.maxImageExtent.width),
                    std::clamp(height, caps.minImageExtent.height, caps.maxImageExtent.height)};
    }

    uint32_t image_count = std::max(caps.minImageCount, m_min_image_count);
    if (caps.maxImageCount > 0)
    {
        image_count = std::min(image_count, caps.maxImageCount);
    }

    const VkSwapchainKHR old = m_swapchain;
    VkSwapchainCreateInfoKHR info{VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR};
    info.surface = m_surface;
    info.minImageCount = image_count;
    info.imageFormat = m_format.format;
    info.imageColorSpace = m_format.colorSpace;
    info.imageExtent = m_extent;
    info.imageArrayLayers = 1;
    info.imageUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
    if (caps.supportedUsageFlags & VK_IMAGE_USAGE_TRANSFER_SRC_BIT)
    {
        info.imageUsage |= VK_IMAGE_USAGE_TRANSFER_SRC_BIT; // screenshots (take_capture())
    }
    info.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
    info.preTransform = (caps.supportedTransforms & VK_SURFACE_TRANSFORM_IDENTITY_BIT_KHR)
                            ? VK_SURFACE_TRANSFORM_IDENTITY_BIT_KHR
                            : caps.currentTransform;
    info.compositeAlpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
    for (VkCompositeAlphaFlagBitsKHR a :
         {VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR, VK_COMPOSITE_ALPHA_INHERIT_BIT_KHR,
          VK_COMPOSITE_ALPHA_PRE_MULTIPLIED_BIT_KHR, VK_COMPOSITE_ALPHA_POST_MULTIPLIED_BIT_KHR})
    {
        if (caps.supportedCompositeAlpha & a)
        {
            info.compositeAlpha = a;
            break;
        }
    }
    info.presentMode = m_present_mode;
    info.clipped = VK_TRUE;
    info.oldSwapchain = old;
    VK_CHECK(vkCreateSwapchainKHR(device, &info, m_ctx.allocator(), &m_swapchain));

    destroy_swapchain_resources();
    if (old)
    {
        vkDestroySwapchainKHR(device, old, m_ctx.allocator());
    }

    uint32_t count = 0;
    VK_CHECK(vkGetSwapchainImagesKHR(device, m_swapchain, &count, nullptr));
    m_images.resize(count);
    VK_CHECK(vkGetSwapchainImagesKHR(device, m_swapchain, &count, m_images.data()));

    m_views.resize(count);
    m_framebuffers.resize(count);
    m_render_finished.resize(count);
    for (uint32_t i = 0; i < count; ++i)
    {
        VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
        view.image = m_images[i];
        view.viewType = VK_IMAGE_VIEW_TYPE_2D;
        view.format = m_format.format;
        view.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        view.subresourceRange.levelCount = 1;
        view.subresourceRange.layerCount = 1;
        VK_CHECK(vkCreateImageView(device, &view, m_ctx.allocator(), &m_views[i]));

        VkFramebufferCreateInfo fb{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
        fb.renderPass = m_render_pass;
        fb.attachmentCount = 1;
        fb.pAttachments = &m_views[i];
        fb.width = m_extent.width;
        fb.height = m_extent.height;
        fb.layers = 1;
        VK_CHECK(vkCreateFramebuffer(device, &fb, m_ctx.allocator(), &m_framebuffers[i]));

        VkSemaphoreCreateInfo sem{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
        VK_CHECK(vkCreateSemaphore(device, &sem, m_ctx.allocator(), &m_render_finished[i]));
    }
}

void Swapchain::destroy_swapchain_resources()
{
    const VkDevice device = m_ctx.device();
    for (VkFramebuffer fb : m_framebuffers)
    {
        vkDestroyFramebuffer(device, fb, m_ctx.allocator());
    }
    for (VkImageView v : m_views)
    {
        vkDestroyImageView(device, v, m_ctx.allocator());
    }
    for (VkSemaphore s : m_render_finished)
    {
        vkDestroySemaphore(device, s, m_ctx.allocator());
    }
    m_framebuffers.clear();
    m_views.clear();
    m_render_finished.clear();
    m_images.clear();
}

bool Swapchain::update(int width, int height)
{
    if (width <= 0 || height <= 0)
    {
        return false;
    }
    if (!m_needs_rebuild && m_extent.width == uint32_t(width) && m_extent.height == uint32_t(height))
    {
        return false;
    }

    m_ctx.wait_idle(); // no frame may still use the old images
    create_swapchain(uint32_t(width), uint32_t(height));
    m_needs_rebuild = false;
    return true;
}

void Swapchain::set_clear_color(const std::array<float, 4>& c)
{
    // Premultiplied, as in the ImGui examples.
    m_clear.color = {{c[0] * c[3], c[1] * c[3], c[2] * c[3], c[3]}};
}

void Swapchain::render(ImDrawData* draw_data, const RecordFn& record_before)
{
    const VkDevice device = m_ctx.device();
    Frame& f = m_frames[m_frame];
    m_image_acquired = false;

    // Wait until this frame slot's previous submission finished.
    VK_CHECK(vkWaitForFences(device, 1, &f.in_flight, VK_TRUE, UINT64_MAX));

    const VkResult acquired =
        vkAcquireNextImageKHR(device, m_swapchain, m_acquire_timeout, f.image_acquired, VK_NULL_HANDLE, &m_image_index);
    if (acquired == VK_TIMEOUT || acquired == VK_NOT_READY)
    {
        return; // see set_waiting()
    }
    if (acquired == VK_ERROR_OUT_OF_DATE_KHR)
    {
        m_needs_rebuild = true;
        return; // nothing acquired, the fence stays signaled
    }
    if (acquired == VK_SUBOPTIMAL_KHR)
    {
        m_needs_rebuild = true; // still a valid image: render and present it, rebuild afterwards
    }
    else
    {
        VK_CHECK(acquired);
    }
    m_image_acquired = true;

    VK_CHECK(vkResetFences(device, 1, &f.in_flight));
    VK_CHECK(vkResetCommandPool(device, f.pool, 0));

    VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    VK_CHECK(vkBeginCommandBuffer(f.cb, &begin));

    if (record_before)
    {
        record_before(f.cb);
    }

    VkRenderPassBeginInfo rp{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
    rp.renderPass = m_render_pass;
    rp.framebuffer = m_framebuffers[m_image_index];
    rp.renderArea.extent = m_extent;
    rp.clearValueCount = 1;
    rp.pClearValues = &m_clear;
    vkCmdBeginRenderPass(f.cb, &rp, VK_SUBPASS_CONTENTS_INLINE);
    ImGui_ImplVulkan_RenderDrawData(draw_data, f.cb);
    vkCmdEndRenderPass(f.cb);
    if (m_capture_requested)
    {
        record_capture(f.cb);
    }

    VK_CHECK(vkEndCommandBuffer(f.cb));

    const VkPipelineStageFlags wait_stage = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    submit.waitSemaphoreCount = 1;
    submit.pWaitSemaphores = &f.image_acquired;
    submit.pWaitDstStageMask = &wait_stage;
    submit.commandBufferCount = 1;
    submit.pCommandBuffers = &f.cb;
    submit.signalSemaphoreCount = 1;
    submit.pSignalSemaphores = &m_render_finished[m_image_index];
    VK_CHECK(vkQueueSubmit(m_ctx.queue(), 1, &submit, f.in_flight));
}

void Swapchain::present()
{
    if (!m_image_acquired)
    {
        return;
    }
    m_image_acquired = false;

    VkPresentInfoKHR info{VK_STRUCTURE_TYPE_PRESENT_INFO_KHR};
    info.waitSemaphoreCount = 1;
    info.pWaitSemaphores = &m_render_finished[m_image_index];
    info.swapchainCount = 1;
    info.pSwapchains = &m_swapchain;
    info.pImageIndices = &m_image_index;
    const VkResult err = vkQueuePresentKHR(m_ctx.queue(), &info);
    if (err == VK_ERROR_OUT_OF_DATE_KHR || err == VK_SUBOPTIMAL_KHR)
    {
        m_needs_rebuild = true;
    }
    else
    {
        VK_CHECK(err);
    }

    m_frame = (m_frame + 1) % frames_in_flight;
}

void Swapchain::request_capture()
{
    m_capture_requested = true;
}

void Swapchain::record_capture(VkCommandBuffer cb)
{
    m_capture_requested = false;
    const VkImage image = m_images[m_image_index];
    m_capture_extent = m_extent;
    m_capture = Buffer(m_ctx, VkDeviceSize(m_extent.width) * m_extent.height * 4, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                       VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
    auto barrier = [&](VkImageLayout from, VkImageLayout to, VkAccessFlags src, VkAccessFlags dst) {
        VkImageMemoryBarrier b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
        b.oldLayout = from;
        b.newLayout = to;
        b.srcAccessMask = src;
        b.dstAccessMask = dst;
        b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.image = image;
        b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, 0, 0, nullptr,
                             0, nullptr, 1, &b);
    };
    barrier(VK_IMAGE_LAYOUT_PRESENT_SRC_KHR, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,
            VK_ACCESS_TRANSFER_READ_BIT);
    VkBufferImageCopy copy{};
    copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
    copy.imageExtent = {m_extent.width, m_extent.height, 1};
    vkCmdCopyImageToBuffer(cb, image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, m_capture.handle(), 1, &copy);
    barrier(VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR, VK_ACCESS_TRANSFER_READ_BIT, 0);
    m_capture_recorded = true;
}

std::optional<Swapchain::Capture> Swapchain::take_capture()
{
    if (!m_capture_recorded)
    {
        return std::nullopt;
    }
    m_capture_recorded = false;
    m_ctx.wait_idle();
    Capture capture{m_capture_extent.width, m_capture_extent.height, {}};
    capture.rgba.resize(size_t(capture.width) * capture.height * 4);
    m_capture.read(capture.rgba.data(), capture.rgba.size());
    m_capture = {};
    const bool bgr = m_format.format == VK_FORMAT_B8G8R8A8_UNORM || m_format.format == VK_FORMAT_B8G8R8A8_SRGB;
    for (size_t i = 0; i < capture.rgba.size(); i += 4)
    {
        if (bgr)
        {
            std::swap(capture.rgba[i], capture.rgba[i + 2]);
        }
        capture.rgba[i + 3] = 255; // the window is opaque
    }
    return capture;
}

} // namespace mesh_tools::viewer

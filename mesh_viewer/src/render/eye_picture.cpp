#include "eye_picture.hpp"

#include "platform/paths.hpp"
#include "vulkan/context.hpp"
#include "vulkan/vk_check.hpp"

#include <imgui_impl_vulkan.h>

#include <algorithm>
#include <atomic>
#include <cmath>

namespace mesh_tools::viewer
{

using Eigen::Vector2f;

namespace
{

struct Push // eye_picture.frag
{
    Eigen::Vector4f middle;
    Eigen::Vector4f outer;
    float border = 1.0f;
    float everywhere = 0.0f;
    float half_outer = 0.5f;
    float sharpness = -1.0f;
    float over_time = 0.0f;
    float outlined = 0.0f;
    Eigen::Vector2f scale = Eigen::Vector2f::Ones();
    std::array<Eigen::Vector4f, 4> outline{};
};
static_assert(sizeof(Push) == 128); // (all that every device has)

Vector2f to_vector(VkExtent2D size)
{
    return {float(size.width), float(size.height)};
}

VkSampleCountFlagBits sample_bits(int samples)
{
    return static_cast<VkSampleCountFlagBits>(samples);
}

// Asked for, and possible.
bool over_time(const VulkanContext& ctx, const EyeQuality& quality)
{
    return quality.over_time && PictureHistory::supports(ctx, ctx.max_usable_samples(sample_bits(quality.samples)));
}

// Around the picture in the headset's image: what was in it does not matter.
VkRenderPass make_pass(const VulkanContext& ctx, VkFormat format)
{
    VkAttachmentDescription color{};
    color.format = format;
    color.samples = VK_SAMPLE_COUNT_1_BIT;
    color.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    color.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    color.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    color.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    color.finalLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
    const VkAttachmentReference color_ref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    VkSubpassDescription subpass{};
    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachmentCount = 1;
    subpass.pColorAttachments = &color_ref;
    // 0: the picture before was shown in the window (record_copy()). 1: for whoever reads it next.
    VkSubpassDependency deps[2]{};
    deps[0].srcSubpass = VK_SUBPASS_EXTERNAL;
    deps[0].dstSubpass = 0;
    deps[0].srcStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    deps[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    deps[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    deps[1].srcSubpass = 0;
    deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
    deps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    deps[1].dstStageMask = VK_PIPELINE_STAGE_ALL_COMMANDS_BIT;
    deps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    deps[1].dstAccessMask = VK_ACCESS_MEMORY_READ_BIT;
    VkRenderPassCreateInfo info{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
    info.attachmentCount = 1;
    info.pAttachments = &color;
    info.subpassCount = 1;
    info.pSubpasses = &subpass;
    info.dependencyCount = 2;
    info.pDependencies = deps;
    VkRenderPass pass = VK_NULL_HANDLE;
    VK_CHECK(vkCreateRenderPass(ctx.device(), &info, nullptr, &pass));
    return pass;
}

} // namespace

EyePicture::EyePicture(const VulkanContext& ctx, const EyeQuality& quality, VkFormat format)
    : m_ctx(ctx), m_quality(quality), m_format(format),
      m_middle(ctx, sample_bits(quality.samples), true, over_time(ctx, quality)), m_pass(make_pass(ctx, format)),
      m_middle_image(ctx, VK_FILTER_LINEAR), m_outer_image(ctx, VK_FILTER_LINEAR), m_timer(ctx), m_copy_timer(ctx)
{
    if (quality.middle < 1.0f)
    {
        m_outer.emplace(ctx, sample_bits(quality.outer_samples), true);
    }
    if (over_time(ctx, quality))
    {
        m_history.emplace(ctx, m_middle.samples());
    }
    m_pipeline = PipelineBuilder(ctx)
                     .depth(false, false)
                     .push_constant_size(sizeof(Push))
                     .descriptor_set_layout(m_middle_image.layout())
                     .descriptor_set_layout(m_outer_image.layout())
                     .shaders(shader_path("fullscreen.vert.spv"), shader_path("eye_picture.frag.spv"))
                     .build(m_pass);
}

EyePicture::~EyePicture()
{
    m_ctx.wait_idle();
    drop_copy();
    for (const auto& [view, framebuffer] : m_framebuffers)
    {
        vkDestroyFramebuffer(m_ctx.device(), framebuffer, nullptr);
    }
    vkDestroyRenderPass(m_ctx.device(), m_pass, nullptr);
}

VkRect2D EyePicture::middle_of(const Frustum& eye, VkExtent2D picture, float middle, const Vector2f& look_at)
{
    const auto along = [middle](float ahead, uint32_t pixels) { // ahead: -1..1
        const auto n = std::min(uint32_t(std::ceil(middle * float(pixels) / 8.0f)) * 8u, pixels);
        const float first = 0.5f * (ahead + 1.0f) * float(pixels) - 0.5f * float(n);
        return std::pair{int32_t(std::lround(std::clamp(first, 0.0f, float(pixels - n)))), n};
    };
    const Vector2f ahead = (look_at - eye.center).cwiseQuotient(eye.half); // (y up)
    const auto [x, width] = along(ahead.x(), picture.width);
    const auto [y, height] = along(-ahead.y(), picture.height);
    return {{x, y}, {width, height}};
}

Frustum EyePicture::part_of(const Frustum& eye, const Vector2f& picture, const Vector2f& from, const Vector2f& to)
{
    const Vector2f middle = (from + to).cwiseQuotient(picture) - Vector2f::Ones(); // -1..1, y down
    Frustum part = eye;
    part.center += Vector2f(middle.x(), -middle.y()).cwiseProduct(eye.half);
    part.half = (to - from).cwiseQuotient(picture).cwiseProduct(eye.half);
    return part;
}

void EyePicture::resize(uint32_t width, uint32_t height)
{
    resize({width, height}, {width, height});
}

void EyePicture::resize(VkExtent2D most, VkExtent2D images)
{
    m_ctx.wait_idle();
    drop_copy();
    m_size = m_part = most;
    m_images = images;
    const VkExtent2D middle = middle_of(Frustum{}, m_size, m_quality.middle).extent;
    m_middle.resize(middle.width, middle.height);
    m_middle_image.set_image(m_middle.view());
    m_middle_shown = m_middle_image.set();
    if (m_history)
    {
        m_history->resize(middle, m_middle.view(), m_middle.depth_view());
    }
    m_outer_image.set_image(m_middle.light_view()); // (it is never read then)
    if (m_outer)
    {
        const Vector2f outer = (m_quality.outer_scale * to_vector(m_size)).array().ceil();
        m_outer->resize(uint32_t(outer.x()), uint32_t(outer.y()));
        m_outer_image.set_image(m_outer->light_view());
    }
}

void EyePicture::draw_part(uint32_t width, uint32_t height, float pixel_scale)
{
    m_part = {std::clamp(width, 1u, m_size.width), std::clamp(height, 1u, m_size.height)};
    m_pixel_scale = pixel_scale;
}

Vector2f EyePicture::size() const
{
    return to_vector(m_part);
}

VkExtent2D EyePicture::handed_over() const
{
    return {std::min(m_part.width, m_images.width), std::min(m_part.height, m_images.height)};
}

void EyePicture::look_at(const Vector2f& point)
{
    m_look_at = point;
}

void EyePicture::set_calm(const std::optional<float>& sharpness)
{
    m_calm = sharpness;
}

void EyePicture::set_skip_hidden(bool on)
{
    m_middle.set_skip_hidden(on);
    if (m_outer)
    {
        m_outer->set_skip_hidden(on);
    }
}

void EyePicture::record(VkCommandBuffer cb, VkImageView target, const Frustum& eye, std::span<const DrawItem> items,
                        std::span<const GlyphDrawItem> glyphs, std::span<const HighlightItem> highlight,
                        const RenderSettings& settings, std::span<const MarkItem> marks, const RoomItems& room)
{
    m_rect = middle_of(eye, m_part, m_quality.middle, m_look_at);
    const Vector2f from(float(m_rect.offset.x), float(m_rect.offset.y));
    const Vector2f to = from + to_vector(m_rect.extent);
    m_middle.draw_part(m_rect.extent.width, m_rect.extent.height);
    m_middle.set_pixel_scale(m_pixel_scale);
    // Of transparent surfaces there is no depth that says where they were.
    const bool mix = m_history && !(settings.show_surface && settings.surface_opacity < 1.0f);
    m_middle.set_shift(mix ? m_history->shift() : Vector2f(Vector2f::Zero()));
    m_middle.set_round(m_outer.has_value());
    m_middle.record(cb, part_of(eye, size(), from, to), items, glyphs, highlight, settings, marks, room);
    if (m_outer)
    {
        const Vector2f outer = (m_quality.outer_scale * size()).array().ceil();
        m_outer->draw_part(uint32_t(outer.x()), uint32_t(outer.y()));
        m_outer->set_pixel_scale(m_pixel_scale * m_quality.outer_scale);
        // Not needed where only the middle shows. (One pixel more: its neighbors are read, too.)
        // The largest rectangle of this shape in the ellipse.
        const Vector2f middle = 0.5f * (from + to);
        const Vector2f half = 0.5f * std::sqrt(0.5f) * (1.0f - m_quality.border) * (to - from) -
                              Vector2f::Constant(1.0f + 1.0f / m_quality.outer_scale);
        const bool covers = half.minCoeff() > 0.0f;
        m_outer->set_covered(covers ? std::optional(part_of(eye, size(), middle - half, middle + half)) : std::nullopt);
        m_outer->record(cb, eye, items, glyphs, highlight, settings, marks, room);
    }
    m_timer.begin(cb);
    m_middle_shown = m_middle_image.set();
    if (mix)
    {
        m_history->record(cb, part_of(eye, size(), from, to), m_rect.extent);
        m_middle_shown = m_history->result();
        m_timer.mark(cb, "over time");
    }
    else if (m_history)
    {
        m_history->forget();
    }
    put_together(cb, framebuffer(target));
    m_timer.mark(cb, "put together");
}

void EyePicture::put_together(VkCommandBuffer cb, VkFramebuffer target) const
{
    VkRenderPassBeginInfo info{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
    info.renderPass = m_pass;
    info.framebuffer = target;
    info.renderArea.extent = handed_over();
    vkCmdBeginRenderPass(cb, &info, VK_SUBPASS_CONTENTS_INLINE);
    const Vector2f pixels = to_vector(info.renderArea.extent);
    const VkViewport viewport{0.0f, 0.0f, pixels.x(), pixels.y(), 0.0f, 1.0f};
    vkCmdSetViewport(cb, 0, 1, &viewport);
    vkCmdSetScissor(cb, 0, 1, &info.renderArea);
    m_pipeline.bind(cb);
    const VkDescriptorSet sets[] = {m_middle_shown, m_outer_image.set()};
    vkCmdBindDescriptorSets(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, m_pipeline.layout(), 0, 2, sets, 0, nullptr);
    const Vector2f from(float(m_rect.offset.x), float(m_rect.offset.y));
    const Vector2f to = from + to_vector(m_rect.extent);
    Push push;
    push.middle << from, to;
    push.border = std::max(m_quality.border, 1e-3f);
    push.scale = size().cwiseQuotient(pixels);
    push.half_outer = m_outer && m_outer->samples() == VK_SAMPLE_COUNT_1_BIT ? 0.5f / m_quality.outer_scale : 0.0f;
    if (push.scale.maxCoeff() > 1.0f)
    {
        push.half_outer = std::max(push.half_outer, 0.25f * push.scale.maxCoeff());
    }
    push.everywhere = m_outer ? 0.0f : 1.0f;
    push.over_time = m_history && m_middle_shown == m_history->result() ? 1.0f : 0.0f;
    push.sharpness = m_calm ? std::clamp(*m_calm, 0.0f, 1.0f) : -1.0f;
    if (m_outline)
    {
        push.outlined = 1.0f;
        for (size_t i = 0; i < push.outline.size(); ++i)
        {
            push.outline[i] << (*m_outline)[i], 0.0f;
        }
    }
    if (m_outer)
    {
        const Vector2f all = (m_quality.outer_scale * to_vector(m_size)).array().ceil(); // the image
        const Vector2f drawn = m_outer->size();
        push.outer << drawn.cwiseQuotient(size()).cwiseQuotient(all),
            (drawn - Vector2f::Constant(0.5f)).cwiseQuotient(all);
    }
    m_pipeline.push_constants(cb, push);
    vkCmdDraw(cb, 3, 1, 0, 0);
    vkCmdEndRenderPass(cb);
}

VkFramebuffer EyePicture::framebuffer(VkImageView view)
{
    const auto known =
        std::find_if(m_framebuffers.begin(), m_framebuffers.end(), [&](const auto& f) { return f.first == view; });
    if (known != m_framebuffers.end())
    {
        return known->second;
    }
    VkFramebufferCreateInfo info{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
    info.renderPass = m_pass;
    info.attachmentCount = 1;
    info.pAttachments = &view;
    info.width = m_images.width;
    info.height = m_images.height;
    info.layers = 1;
    VkFramebuffer framebuffer = VK_NULL_HANDLE;
    VK_CHECK(vkCreateFramebuffer(m_ctx.device(), &info, nullptr, &framebuffer));
    m_framebuffers.emplace_back(view, framebuffer);
    return framebuffer;
}

void EyePicture::record_copy(VkCommandBuffer cb)
{
    if (!m_copy.valid())
    {
        // Written as light, shown by the user interface as display values.
        m_copy = Image(m_ctx, {.width = m_images.width,
                               .height = m_images.height,
                               .format = VK_FORMAT_R8G8B8A8_UNORM,
                               .usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT |
                                        VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
                               .second_format = m_format});
        m_copy_texture =
            ImTextureID(ImGui_ImplVulkan_AddTexture(m_copy.view(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL));
        static std::atomic<uint64_t> copies = 0; // of all of them
        m_copy_number = ++copies;
    }
    m_copy_timer.begin(cb);
    put_together(cb, framebuffer(m_copy.second_view()));
    m_copy_timer.mark(cb, "copy for the window");
    VkImageMemoryBarrier b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
    b.image = m_copy.handle();
    b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    b.oldLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
    b.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    b.srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    b.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0,
                         nullptr, 0, nullptr, 1, &b);
}

void EyePicture::drop_copy()
{
    if (!m_copy.valid())
    {
        return;
    }
    const auto known = std::find_if(m_framebuffers.begin(), m_framebuffers.end(),
                                    [&](const auto& f) { return f.first == m_copy.second_view(); });
    if (known != m_framebuffers.end())
    {
        vkDestroyFramebuffer(m_ctx.device(), known->second, nullptr);
        m_framebuffers.erase(known);
    }
    ImGui_ImplVulkan_RemoveTexture(VkDescriptorSet(m_copy_texture));
    m_copy_texture = 0;
    m_copy = {};
}

RgbaImage EyePicture::read()
{
    m_ctx.wait_idle();
    m_ctx.immediate_submit([this](VkCommandBuffer cb) { record_copy(cb); });
    const VkExtent2D pixels = handed_over();
    return read_image(m_ctx, m_copy.handle(), pixels.width, pixels.height, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
}

double EyePicture::gpu_ms() const
{
    return m_middle.gpu_timer().total_ms() + (m_outer ? m_outer->gpu_timer().total_ms() : 0.0) + m_timer.total_ms();
}

double EyePicture::last_gpu_ms() const
{
    return m_middle.gpu_timer().last_total_ms() + (m_outer ? m_outer->gpu_timer().last_total_ms() : 0.0) +
           m_timer.last_total_ms();
}

double EyePicture::copy_ms() const
{
    return m_copy_timer.total_ms();
}

std::vector<std::pair<std::string, double>> EyePicture::gpu_sections() const
{
    std::vector<std::pair<std::string, double>> out;
    const auto add = [&](const GpuTimer& timer, const std::string& prefix) {
        for (const GpuTimer::Section& s : timer.sections())
        {
            out.emplace_back(prefix + s.name, s.ms);
        }
    };
    add(m_middle.gpu_timer(), "");
    if (m_outer)
    {
        add(m_outer->gpu_timer(), "outer ");
    }
    add(m_timer, "");
    return out;
}

} // namespace mesh_tools::viewer

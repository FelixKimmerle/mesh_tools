#include "picture_history.hpp"

#include "platform/paths.hpp"
#include "vulkan/context.hpp"
#include "vulkan/vk_check.hpp"

#include <algorithm>
#include <utility>

namespace mesh_tools::viewer
{

using Eigen::Vector2f;

namespace
{

constexpr float share = 0.12f;  // of a new picture
constexpr float spread = 1.25f; // see the shader
constexpr uint32_t shifts = 8;  // then again from the first
// (8 bits are too few: a tenth of a small difference would be rounded away)
constexpr VkFormat format = VK_FORMAT_A2B10G10R10_UNORM_PACK32;

struct Push // picture_history.glsl
{
    Eigen::Matrix<float, 4, 3> there; // (a column here is a row there)
    Vector2f from_depth, shift, size, size_before, texel_before;
    float share = 1.0f, spread = 1.0f;
};
static_assert(sizeof(Push) == 96);

Vector2f to_vector(VkExtent2D size)
{
    return {float(size.width), float(size.height)};
}

// The digits of n after the point, the other way round: evenly spread over 0..1 whenever one stops.
float spread_evenly(uint32_t n, uint32_t base)
{
    float out = 0.0f, digit = 1.0f;
    for (; n > 0; n /= base)
    {
        digit /= float(base);
        out += digit * float(n % base);
    }
    return out;
}

VkRenderPass make_pass(const VulkanContext& ctx)
{
    VkAttachmentDescription color{};
    color.format = format;
    color.samples = VK_SAMPLE_COUNT_1_BIT;
    color.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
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
    // 0: the picture before the last read what is written now. 1: read next, by the same kind of shader.
    VkSubpassDependency deps[2]{};
    deps[0].srcSubpass = VK_SUBPASS_EXTERNAL;
    deps[0].dstSubpass = 0;
    deps[0].srcStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    deps[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    deps[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    deps[1].srcSubpass = 0;
    deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
    deps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    deps[1].dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    deps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    deps[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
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

bool PictureHistory::supports(const VulkanContext& ctx, VkSampleCountFlagBits samples)
{
    return (ctx.properties().limits.sampledImageDepthSampleCounts & samples) != 0;
}

PictureHistory::PictureHistory(const VulkanContext& ctx, VkSampleCountFlagBits samples)
    : m_ctx(ctx), m_pass(make_pass(ctx)), m_picture(ctx, VK_FILTER_NEAREST), m_depth(ctx, VK_FILTER_NEAREST)
{
    for (Result& r : m_results)
    {
        r.set = std::make_unique<SampledImageSet>(ctx, VK_FILTER_LINEAR);
    }
    const bool several = samples != VK_SAMPLE_COUNT_1_BIT;
    m_pipeline = PipelineBuilder(ctx)
                     .depth(false, false)
                     .push_constant_size(sizeof(Push))
                     .descriptor_set_layout(m_picture.layout())
                     .descriptor_set_layout(m_depth.layout())
                     .descriptor_set_layout(m_results[0].set->layout())
                     .shaders(shader_path("fullscreen.vert.spv"),
                              shader_path(several ? "picture_history_ms.frag.spv" : "picture_history.frag.spv"))
                     .build(m_pass);
}

PictureHistory::~PictureHistory()
{
    destroy();
    vkDestroyRenderPass(m_ctx.device(), m_pass, nullptr);
}

void PictureHistory::destroy()
{
    for (Result& r : m_results)
    {
        vkDestroyFramebuffer(m_ctx.device(), std::exchange(r.framebuffer, VK_NULL_HANDLE), nullptr);
        r.image = {};
    }
}

void PictureHistory::resize(VkExtent2D size, VkImageView picture, VkImageView depth)
{
    destroy();
    forget();
    m_size = size;
    m_picture.set_image(picture);
    m_depth.set_image(depth);
    for (Result& r : m_results)
    {
        r.image = Image(m_ctx, {.width = size.width,
                                .height = size.height,
                                .format = format,
                                .usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT});
        r.set->set_image(r.image.view());
        const VkImageView view = r.image.view();
        VkFramebufferCreateInfo info{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
        info.renderPass = m_pass;
        info.attachmentCount = 1;
        info.pAttachments = &view;
        info.width = size.width;
        info.height = size.height;
        info.layers = 1;
        VK_CHECK(vkCreateFramebuffer(m_ctx.device(), &info, nullptr, &r.framebuffer));
    }
    // The first picture has the other image bound, too, but nothing to read there.
    m_ctx.immediate_submit([&](VkCommandBuffer cb) {
        VkImageMemoryBarrier b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
        b.image = m_results[m_last].image.handle();
        b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        b.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        b.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0,
                             nullptr, 0, nullptr, 1, &b);
    });
}

Vector2f PictureHistory::shift() const
{
    const uint32_t n = m_pictures % shifts + 1;
    return {spread_evenly(n, 2) - 0.5f, spread_evenly(n, 3) - 0.5f};
}

void PictureHistory::forget()
{
    m_before.reset();
    m_pictures = 0;
}

VkDescriptorSet PictureHistory::result() const
{
    return m_results[m_last].set->set();
}

Eigen::Matrix<double, 3, 4> PictureHistory::way_back(const Frustum& now, VkExtent2D size, const Frustum& before,
                                                     VkExtent2D size_before)
{
    using Eigen::Matrix3d;
    // From a pixel to the ray through it, up to depth 1. From such a point, seen from the other eye, to its pixel.
    const Eigen::Vector2d half = now.half.cast<double>(), center = now.center.cast<double>();
    Matrix3d ray;
    ray << 2.0 * half.x() / size.width, 0.0, center.x() - half.x(), //
        0.0, -2.0 * half.y() / size.height, center.y() + half.y(),  //
        0.0, 0.0, -1.0;
    const Eigen::Vector2d half_before = before.half.cast<double>(), center_before = before.center.cast<double>();
    const double w = 0.5 * size_before.width, h = 0.5 * size_before.height;
    Matrix3d pixel;
    pixel << w / half_before.x(), 0.0, w * (center_before.x() / half_before.x() - 1.0), //
        0.0, -h / half_before.y(), -h * (center_before.y() / half_before.y() + 1.0),    //
        0.0, 0.0, -1.0;
    const Matrix3d to_before = before.orientation.cast<double>().normalized().toRotationMatrix().transpose();
    Eigen::Matrix<double, 3, 4> out;
    out << pixel * to_before * now.orientation.cast<double>().normalized().toRotationMatrix() * ray,
        pixel * to_before * (now.eye - before.eye);
    return out;
}

void PictureHistory::record(VkCommandBuffer cb, const Frustum& eye, VkExtent2D part)
{
    const Result& before = m_results[m_last];
    const Result& next = m_results[1 - m_last];
    Push push;
    push.there.setZero(); // (nothing before)
    push.size_before = Vector2f::Ones();
    if (m_before)
    {
        push.there = way_back(eye, part, m_before->eye, m_before->part).cast<float>().transpose();
        push.size_before = to_vector(m_before->part);
    }
    // z = -a + b / depth, see Frustum::projection_matrix()
    const Eigen::Matrix4d projection = eye.projection_matrix().cast<double>();
    push.from_depth = Eigen::Vector2d(1.0 / projection(2, 3), projection(2, 2) / projection(2, 3)).cast<float>();
    push.shift = shift();
    push.size = to_vector(part);
    push.texel_before = to_vector(m_size).cwiseInverse();
    push.share = std::max(share, 1.0f / float(std::min(m_pictures, 1000u) + 1));
    push.spread = spread;

    VkRenderPassBeginInfo info{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
    info.renderPass = m_pass;
    info.framebuffer = next.framebuffer;
    info.renderArea.extent = part;
    vkCmdBeginRenderPass(cb, &info, VK_SUBPASS_CONTENTS_INLINE);
    const VkViewport viewport{0.0f, 0.0f, float(part.width), float(part.height), 0.0f, 1.0f};
    vkCmdSetViewport(cb, 0, 1, &viewport);
    vkCmdSetScissor(cb, 0, 1, &info.renderArea);
    m_pipeline.bind(cb);
    const VkDescriptorSet sets[] = {m_picture.set(), m_depth.set(), before.set->set()};
    vkCmdBindDescriptorSets(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, m_pipeline.layout(), 0, 3, sets, 0, nullptr);
    m_pipeline.push_constants(cb, push);
    vkCmdDraw(cb, 3, 1, 0, 0);
    vkCmdEndRenderPass(cb);

    m_last = 1 - m_last;
    ++m_pictures;
    m_before = {eye, part};
}

} // namespace mesh_tools::viewer

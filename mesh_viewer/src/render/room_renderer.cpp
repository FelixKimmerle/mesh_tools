#include "room_renderer.hpp"

#include "camera.hpp"
#include "platform/paths.hpp"
#include "vulkan/context.hpp"

#include <algorithm>

namespace mesh_tools::viewer
{

namespace
{

// Must match picture.vert / picture.frag.
struct PicturePushConstants
{
    std::array<float, 16> place; // ToPicture::rows
    std::array<float, 4> uv;
    std::array<float, 4> params;
};
static_assert(sizeof(PicturePushConstants) <= 128);

// Must match tunnel.frag.
struct TunnelPushConstants
{
    std::array<std::array<float, 4>, 3> axes;
    std::array<float, 4> image;
    std::array<float, 4> background;
    std::array<float, 4> line;
    std::array<float, 4> params;
};
static_assert(sizeof(TunnelPushConstants) <= 128);

} // namespace

RoomRenderer::RoomRenderer(const VulkanContext& ctx, VkRenderPass pass, VkSampleCountFlagBits samples,
                           VkDescriptorSetLayout picture_layout, PipelineBuilder::Alpha alpha)
    : m_picture(PipelineBuilder(ctx)
                    .shaders(shader_path("picture.vert.spv"), shader_path("picture.frag.spv"))
                    .topology(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP)
                    .alpha_blending(true)
                    .blended_alpha(alpha)
                    .depth(true, true, VK_COMPARE_OP_ALWAYS)
                    .samples(samples)
                    .push_constant_size(sizeof(PicturePushConstants))
                    .descriptor_set_layout(picture_layout)
                    .build(pass)),
      m_tunnel(PipelineBuilder(ctx)
                   .shaders(shader_path("fullscreen.vert.spv"), shader_path("tunnel.frag.spv"))
                   .alpha_blending(true)
                   .blended_alpha(alpha)
                   .depth(false, false)
                   .samples(samples)
                   .push_constant_size(sizeof(TunnelPushConstants))
                   .build(pass))
{
}

void RoomRenderer::record_tunnel(VkCommandBuffer cb, const Frustum& eye, const Eigen::Vector2f& pixels,
                                 const Tunnel& tunnel) const
{
    if (tunnel.strength <= 0.0f)
    {
        return;
    }
    const float strength = std::min(tunnel.strength, 1.0f);
    TunnelPushConstants pc{};
    for (int axis = 0; axis < 3; ++axis)
    {
        const Eigen::Vector3f a = tunnel.eye.linear().col(axis);
        pc.axes[size_t(axis)] = {a.x(), a.y(), a.z(), tunnel.eye.translation()[axis]};
    }
    pc.image = {eye.center.x(), eye.center.y(), eye.half.x(), eye.half.y()};
    pc.background = {tunnel.background[0], tunnel.background[1], tunnel.background[2], std::min(1.0f, 3.0f * strength)};
    pc.line = tunnel.line;
    // closes from the edge of the view
    const float open = eye.half.norm() + eye.center.norm();
    const float inner = open + strength * (tunnel.radius - open);
    pc.params = {inner, inner + 0.35f, 2.0f / pixels.x(), 2.0f / pixels.y()};
    m_tunnel.bind(cb);
    m_tunnel.push_constants(cb, pc);
    vkCmdDraw(cb, 3, 1, 0, 0);
}

void RoomRenderer::record_pictures(VkCommandBuffer cb, const Frustum& eye, std::span<const PictureItem> pictures) const
{
    if (pictures.empty())
    {
        return;
    }
    m_picture.bind(cb);
    VkDescriptorSet bound = VK_NULL_HANDLE;
    for (const PictureItem& picture : pictures)
    {
        if (picture.texture != bound)
        {
            bound = picture.texture;
            vkCmdBindDescriptorSets(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, m_picture.layout(), 0, 1, &bound, 0, nullptr);
        }
        PicturePushConstants pc{};
        const ToPicture place = eye.to_picture(picture.model);
        pc.place = place.rows;
        pc.uv = picture.part;
        pc.params = {picture.opacity, place.depth_offset, 0.0f, 0.0f};
        m_picture.push_constants(cb, pc);
        vkCmdDraw(cb, 4, 1, 0, 0);
    }
}

} // namespace mesh_tools::viewer

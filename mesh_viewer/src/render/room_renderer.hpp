#pragma once

#include "vulkan/pipeline.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <volk.h>

#include <array>
#include <span>

namespace mesh_tools::viewer
{

class VulkanContext;
struct Frustum;

// A rectangle with a picture on it, somewhere in the scene, drawn over it: a menu, a label.
struct PictureItem
{
    VkDescriptorSet texture = VK_NULL_HANDLE;             // SampledImageSet::set() of an image with premultiplied alpha
    std::array<float, 4> part = {0.0f, 0.0f, 1.0f, 1.0f}; // left, top, right, bottom (0..1)
    Eigen::Matrix4d model = Eigen::Matrix4d::Identity();  // of the unit square around 0, facing +z
    float opacity = 1.0f;
};

// Shows only the middle of the view, and around it the background with the floor of the room the viewer
// stands in. Moving that way is less likely to make people dizzy in a headset.
struct Tunnel
{
    float strength = 0.0f;                                 // 0: off, 1: closed as far as `radius`
    float radius = 0.6f;                                   // of the middle, at a distance of 1
    Eigen::Isometry3f eye = Eigen::Isometry3f::Identity(); // in the room (m, y up from the floor)
    std::array<float, 3> background = {0.05f, 0.05f, 0.05f};
    std::array<float, 4> line = {0.6f, 0.7f, 0.76f, 0.35f}; // of the grid, every 50 cm
};

// Draws what a viewer with a headset sees besides the scene. Part of the ViewportRenderer, drawn inside its
// render pass, after the scene.
class RoomRenderer
{
  public:
    // `picture_layout`: SampledImageSet::layout() (of any: they are all alike). `alpha`: see ViewportRenderer.
    RoomRenderer(const VulkanContext& ctx, VkRenderPass pass, VkSampleCountFlagBits samples,
                 VkDescriptorSetLayout picture_layout, PipelineBuilder::Alpha alpha);

    void record_tunnel(VkCommandBuffer cb, const Frustum& eye, const Eigen::Vector2f& pixels,
                       const Tunnel& tunnel) const;
    // In this order, over everything drawn before. They write depth: what comes later can be in front of them.
    void record_pictures(VkCommandBuffer cb, const Frustum& eye, std::span<const PictureItem> pictures) const;

  private:
    Pipeline m_picture;
    Pipeline m_tunnel;
};

} // namespace mesh_tools::viewer

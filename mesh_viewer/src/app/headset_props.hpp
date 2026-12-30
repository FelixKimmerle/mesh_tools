#pragma once

#include "immersive/headset/headset_session.hpp"
#include "immersive/headset/placement.hpp"
#include "immersive/headset/room_panel.hpp"
#include "immersive/headset/scene_hands.hpp"
#include "render/gpu_mesh.hpp"
#include "render/render_settings.hpp"
#include "render/viewport_renderer.hpp"
#include "vulkan/buffer.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <array>
#include <cstdint>
#include <vector>

namespace mesh_tools::viewer
{

class VulkanContext;

// What stands around the scene in the room of somebody with a headset: the floor, their hands, and for everybody
// else the person. (Everything written: HeadsetTools.)
class HeadsetProps
{
  public:
    explicit HeadsetProps(const VulkanContext& ctx);

    // Around the person, wherever they are in their room. Its lines stay on the floor when they walk. `look`: of the
    // view it is drawn in.
    void add_floor(const headset::Placement& place, const Eigen::Isometry3d& head, const RenderSettings& look,
                   std::vector<MarkItem>& marks) const;
    // With rays to what they point at, in the scene or on the menu.
    void add_hands(const headset::SceneHands& scene, const headset::HeadsetFrame& frame, const headset::RoomPanel& menu,
                   const RenderSettings& look, RoomItems& room) const;
    // A figure with a headset on.
    void add_person(const headset::Placement& place, const Eigen::Isometry3d& head, std::vector<DrawItem>& props) const;

    // Of lines on the background of this view: light on dark, dark on light.
    static std::array<float, 4> line_color(const RenderSettings& look, float opacity);

  private:
    GpuMesh m_ball, m_ring, m_box;
    Buffer m_floor, m_ray;
    uint32_t m_floor_vertices = 0;
};

} // namespace mesh_tools::viewer

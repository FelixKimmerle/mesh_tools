#include "headset_props.hpp"

#include "core/generators/surface_generators.hpp"
#include "render/mesh_geometry.hpp"

#include <algorithm>
#include <optional>
#include <span>

namespace mesh_tools::viewer
{

using Eigen::Isometry3d;
using Eigen::Quaterniond;
using Eigen::Vector3d;
using headset::Placement;
using headset::SceneHands;

namespace
{

GpuMesh shape(const VulkanContext& ctx, const proc::Mesh64& mesh)
{
    return GpuMesh(ctx, build_mesh_geometry(mesh, proc::TopologyMode::Boundary, /*origin=*/Vector3d::Zero()));
}

constexpr double floor_step = 0.5; // m, between its lines (as in tunnel.frag)
constexpr float floor_ends = 3.5f; // m, from the person

std::vector<WireVertex> floor_lines()
{
    std::vector<WireVertex> lines;
    constexpr int half = 8;
    static_assert((half - 0.5) * floor_step >= floor_ends);
    for (int i = -half; i <= half; ++i)
    {
        const float at = float(floor_step * i), end = float(floor_step * half);
        add_line(lines, {at, 0.0f, -end}, {at, 0.0f, end});
        add_line(lines, {-end, 0.0f, at}, {end, 0.0f, at});
    }
    return lines;
}

// What a hand looks like, by what it is doing.
std::array<float, 4> hand_color(SceneHands::Activity activity)
{
    switch (activity)
    {
    case SceneHands::Activity::InReach:
        return {0.30f, 0.72f, 0.95f, 1.0f};
    case SceneHands::Activity::Armed:
        return {1.00f, 0.70f, 0.15f, 1.0f};
    case SceneHands::Activity::Holding:
        return {0.30f, 0.88f, 0.42f, 1.0f};
    case SceneHands::Activity::Pointing:
        return {0.80f, 0.86f, 0.92f, 1.0f};
    case SceneHands::Activity::Idle:
        break;
    }
    return {0.55f, 0.58f, 0.62f, 1.0f};
}

// `mesh` made as large as `size` and moved by `offset`, in the axes of something with the pose `pose` in the room.
DrawItem prop(const GpuMesh& mesh, const Placement& place, const Isometry3d& pose, const Vector3d& offset,
              const Vector3d& size, const std::array<float, 4>& color)
{
    Eigen::Matrix4d local = Eigen::Matrix4d::Identity();
    local.topLeftCorner<3, 3>() = size.asDiagonal();
    local.topRightCorner<3, 1>() = offset;
    DrawItem item;
    item.mesh = &mesh;
    item.model = place.model_of(pose) * local;
    item.color = color;
    return item;
}

} // namespace

HeadsetProps::HeadsetProps(const VulkanContext& ctx)
    : m_ball(shape(ctx, proc::gen::uv_sphere(48, 24))), m_ring(shape(ctx, proc::gen::torus(1.0, 0.09, 64, 16))),
      m_box(shape(ctx, proc::gen::box({-0.5, -0.5, -0.5}, {0.5, 0.5, 0.5}, 1, 1, 1)))
{
    const auto upload = [&](const std::vector<WireVertex>& lines) {
        return Buffer::create_device_local(ctx, std::span<const WireVertex>(lines), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);
    };
    const std::vector<WireVertex> floor = floor_lines();
    m_floor = upload(floor);
    m_floor_vertices = static_cast<uint32_t>(floor.size());
    std::vector<WireVertex> ray;
    add_line(ray, Eigen::Vector3f::Zero(), -Eigen::Vector3f::UnitZ());
    m_ray = upload(ray);
}

std::array<float, 4> HeadsetProps::line_color(const RenderSettings& look, float opacity)
{
    const auto& bg = look.background;
    const bool bright = 0.3f * bg[0] + 0.6f * bg[1] + 0.1f * bg[2] > 0.5f;
    return bright ? std::array<float, 4>{0.15f, 0.18f, 0.22f, opacity}
                  : std::array<float, 4>{0.62f, 0.70f, 0.76f, opacity};
}

void HeadsetProps::add_floor(const Placement& place, const Isometry3d& head, const RenderSettings& look,
                             std::vector<MarkItem>& marks) const
{
    // It moves with the person by whole steps, so that its lines stay where they are; nobody sees them come and go,
    // because they fade out around the person.
    const Vector3d person(head.translation().x(), 0.0, head.translation().z());
    Isometry3d there = Isometry3d::Identity();
    there.translation() = floor_step * (person / floor_step).array().round().matrix();
    MarkItem floor;
    floor.vertices = &m_floor;
    floor.count = m_floor_vertices;
    floor.edges = floor.smooth = true;
    floor.color = line_color(look, 0.22f);
    floor.size = 1.5f;
    floor.model = place.model_of(there);
    floor.fade = {(person - there.translation()).cast<float>(), 0.3f * floor_ends, floor_ends};
    marks.push_back(floor);
}

void HeadsetProps::add_hands(const SceneHands& scene, const headset::HeadsetFrame& frame,
                             const headset::RoomPanel& menu, const RenderSettings& look, RoomItems& room) const
{
    const Placement& place = scene.placement();
    const auto dot = [&](const Vector3d& at, double size, const std::array<float, 4>& color) {
        Isometry3d pose = Isometry3d::Identity();
        pose.translation() = at;
        size *= std::max(0.4, (at - frame.head.translation()).norm()); // as large from everywhere
        room.props.push_back(prop(m_ball, place, pose, Vector3d::Zero(), {size, size, size}, color));
    };
    for (size_t i = 0; i < 2; ++i)
    {
        const headset::HandState& hand = frame.hands[i];
        if (!hand.tracked)
        {
            continue;
        }
        const SceneHands::Look& state = scene.looks()[i];
        const std::array<float, 4> color = hand_color(state.activity);
        // A handle in the palm, and a ring in front of it around what the hand would take.
        room.props.push_back(
            prop(m_ball, place, hand.grip, Vector3d::Zero(), {0.017, 0.017, 0.055}, {0.46f, 0.49f, 0.54f, 1.0f}));
        Isometry3d ring = hand.aim;
        ring.translation() = SceneHands::palm(hand);
        room.props.push_back(prop(m_ring, place, ring, Vector3d::Zero(), {0.036, 0.036, 0.036}, color));
        const std::optional<Vector3d> on_menu = menu.target(i);
        if (const std::optional<Vector3d> target = on_menu ? on_menu : state.target)
        {
            const Vector3d from = hand.aim.translation();
            const double length = std::max((*target - from).norm(), 1e-6);
            Isometry3d along = Isometry3d::Identity();
            along.linear() =
                Quaterniond::FromTwoVectors(-Vector3d::UnitZ(), (*target - from) / length).toRotationMatrix();
            along.translation() = from;
            MarkItem ray;
            ray.vertices = &m_ray;
            ray.count = 2;
            ray.edges = ray.smooth = true;
            const bool active =
                state.activity == SceneHands::Activity::Armed || state.activity == SceneHands::Activity::Holding;
            ray.color = active && !on_menu ? color : line_color(look, 0.5f);
            ray.size = 2.0f;
            ray.model = place.model_of(along);
            ray.model.col(2) *= length;
            room.pointers.push_back(ray);
            if (!on_menu)
            {
                dot(*target, 0.004, color);
            }
        }
    }
    const std::array<float, 4> still{1.0f, 0.70f, 0.15f, 1.0f}; // what stays where it is
    if (const auto& zoom = scene.zoom())
    {
        dot(zoom->pivot, 0.006, still);
    }
    if (const auto& turning = scene.turning()) // the axis, a bit longer than the thing
    {
        const double half = 1.1 * turning->radius + 0.05;
        Isometry3d upright = Isometry3d::Identity();
        upright.linear() = Quaterniond::FromTwoVectors(-Vector3d::UnitZ(), Vector3d::UnitY()).toRotationMatrix();
        upright.translation() = turning->center - half * Vector3d::UnitY();
        MarkItem axis;
        axis.vertices = &m_ray;
        axis.count = 2;
        axis.edges = axis.smooth = true;
        axis.color = still;
        axis.size = 2.0f;
        axis.model = place.model_of(upright);
        axis.model.col(2) *= 2.0 * half;
        room.pointers.push_back(axis);
    }
}

void HeadsetProps::add_person(const Placement& place, const Isometry3d& head, std::vector<DrawItem>& props) const
{
    const std::array<float, 4> body{0.42f, 0.56f, 0.72f, 1.0f}, skin{0.80f, 0.82f, 0.85f, 1.0f},
        white{0.95f, 0.95f, 0.96f, 1.0f}, black{0.05f, 0.05f, 0.06f, 1.0f};
    props.push_back(prop(m_ball, place, head, {0.0, 0.0, 0.10}, {0.078, 0.115, 0.098}, skin));
    props.push_back(prop(m_box, place, head, {0.0, 0.0, -0.005}, {0.17, 0.095, 0.075}, white));
    props.push_back(prop(m_box, place, head, {0.0, 0.0, -0.044}, {0.15, 0.075, 0.004}, black));
    Isometry3d chest = Isometry3d::Identity(); // upright below the head
    chest.linear() = headset::heading(head).toRotationMatrix();
    chest.translation() = head * Vector3d(0.0, 0.0, 0.10);
    props.push_back(prop(m_ball, place, chest, {0.0, -0.42, 0.02}, {0.19, 0.27, 0.12}, body));
}

} // namespace mesh_tools::viewer

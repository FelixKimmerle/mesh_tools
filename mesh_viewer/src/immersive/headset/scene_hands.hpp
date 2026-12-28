#pragma once

#include "placement.hpp"
#include "scene/selection.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <array>
#include <functional>
#include <optional>
#include <unordered_map>
#include <utility>

namespace mesh_tools::viewer::headset
{

// A hand controller, as the headset reports it. Poses in the room.
struct HandState
{
    bool tracked = false;
    Eigen::Isometry3d grip = Eigen::Isometry3d::Identity(); // the palm; z along the handle
    Eigen::Isometry3d aim = Eigen::Isometry3d::Identity();  // points along -z
    float squeeze = 0.0f;                                   // grip button, 0..1
    float trigger = 0.0f;
    Eigen::Vector2f stick = Eigen::Vector2f::Zero(); // x right, y forward
    bool primary = false;                            // A / X
    bool secondary = false;                          // B / Y
};

// The part of the scene (a mesh) something was found on: `point` as drawn, scene coordinates.
struct PartHit
{
    ObjectId part = 0;
    Eigen::Vector3d point = Eigen::Vector3d::Zero();
};

// What the hands can find in the scene as it is drawn (moved parts included), scene coordinates.
struct SceneProbe
{
    Eigen::Vector3d center = Eigen::Vector3d::Zero(); // bounding sphere
    double radius = 0.0;                              // 0: empty scene
    // The first surface from `origin` along the unit vector `direction`.
    std::function<std::optional<PartHit>(const Eigen::Vector3d& origin, const Eigen::Vector3d& direction)> ray;
    // A surface within `reach` of `point`.
    std::function<std::optional<PartHit>(const Eigen::Vector3d& point, double reach)> touch;
    // Bounding sphere of a part in its own place.
    std::function<std::pair<Eigen::Vector3d, double>(ObjectId part)> part_sphere;
};

// Moving the scene with both hands.
//
//   Grip     holds the whole scene, trigger only the part (mesh) there, as if it were stuck to the hand.
//   2 grips  hold it at two points: pulling them apart enlarges it.
//   Far away: point at it and press (the hand is armed), then flick the wrist up or pull the hand back:
//            it comes flying, and stays in the hand if the button is still pressed.
//   Stick    left / right: turn around, in steps; up / down: larger / smaller.
//   A / X    puts the scene in front of the viewer again; B / Y puts all parts back.
//
// A part let go near its place slips back into it. Plain math on poses, no OpenXR: see headset_test.cpp.
class SceneHands
{
  public:
    enum class Upright
    {
        WhenLarge, // the scene can be tilted while it is small enough to be an object; as a place it is level
        Always,
        Never,
    };
    struct Settings
    {
        float size = 0.7f; // diameter of the scene when it is put in front of the viewer, m
        Upright upright = Upright::WhenLarge;
        float turn_step = 30.0f; // degrees

        bool operator==(const Settings&) const = default;
    };
    Settings settings;

    // What a hand is doing, for its looks.
    enum class Activity
    {
        Idle,
        InReach,  // could hold something
        Pointing, // at something further away
        Armed,    // waits for the flick
        Holding,
    };
    struct Look
    {
        Activity activity = Activity::Idle;
        double ray = 0.0; // length of its ray from the aim pose, m (0: none)
    };

    struct Feedback
    {
        std::array<float, 2> pulse{}; // vibration, 0: none
    };
    // Once per frame. `dt`: seconds since the last one.
    Feedback update(double dt, const Eigen::Isometry3d& head, const std::array<HandState, 2>& hands,
                    const SceneProbe& probe);

    const Placement& placement() const
    {
        return m_placement;
    }
    // In front of somebody whose head is there, facing them as `facing` says (upright_as_seen()); A / X
    // does it again.
    void place(const Eigen::Isometry3d& head, const Eigen::Quaterniond& facing, const SceneProbe& probe);
    // Nobody has moved the scene since place().
    bool untouched() const
    {
        return m_untouched;
    }

    // Moved parts: where they are drawn = this * where they belong (scene coordinates).
    const std::unordered_map<ObjectId, Eigen::Isometry3d>& parts() const
    {
        return m_parts;
    }
    void return_parts(); // all of them, in a short animation
    template <typename Pred> void forget_parts_if(Pred&& gone)
    {
        std::erase_if(m_parts, [&](const auto& p) { return gone(p.first); });
        std::erase_if(m_homing, [&](const auto& p) { return !m_parts.contains(p.first); });
    }

    const std::array<Look, 2>& looks() const
    {
        return m_looks;
    }
    // Where a hand takes things: a bit in front of it.
    static Eigen::Vector3d palm(const HandState& hand);

  private:
    enum class Phase
    {
        Free,
        Armed,
        Flying,
        Holding,
    };
    struct Hand
    {
        Phase phase = Phase::Free;
        ObjectId part = 0; // what it has: 0 the whole scene
        bool squeezed = false, triggered = false, primary = false, secondary = false, turned = false;
        bool tracked = false;
        Eigen::Isometry3d grip = Eigen::Isometry3d::Identity(); // last frame's
        Eigen::Isometry3d aim = Eigen::Isometry3d::Identity();
        double flick = 0.0, pull = 0.0;                  // rad/s upwards, m/s backwards; smoothed
        Eigen::Vector3d point = Eigen::Vector3d::Zero(); // armed, flying: the point aimed at, in its part's own place
        Eigen::Vector3d from = Eigen::Vector3d::Zero();  // flying: where it started, room
        Eigen::Vector3d to = Eigen::Vector3d::Zero();    // and goes (the hand, while it is held)
        double time = 0.0, duration = 0.0;
        bool let_go = false; // flying, but the button was released
    };

    bool upright(const SceneProbe& probe) const;
    bool in_reach(const Eigen::Vector3d& room, const SceneProbe& probe) const;
    Eigen::Isometry3d part_pose(ObjectId part) const;
    Eigen::Vector3d drawn(const Hand& hand) const; // Hand::point as drawn, room
    void press(int i, bool whole, const HandState& state, const SceneProbe& probe, Feedback& feedback);
    void release(int i, const SceneProbe& probe, Feedback& feedback);
    void hold_scene(double dt, const std::array<HandState, 2>& hands, const SceneProbe& probe);
    void level_out(double dt, const Eigen::Vector3d& pivot);
    void hold_part(Hand& hand, const HandState& state, const Placement& before);
    void fly(int i, double dt, const HandState& state, Feedback& feedback);
    void use_stick(Hand& hand, double dt, const HandState& state, const Eigen::Isometry3d& head,
                   const std::array<HandState, 2>& hands, const SceneProbe& probe);
    double limited(double factor, const SceneProbe& probe) const;
    void look(int i, const HandState& state, const SceneProbe& probe, Feedback& feedback);

    Placement m_placement;
    Eigen::Quaterniond m_facing = Eigen::Quaterniond::Identity();
    bool m_untouched = true;
    std::array<Hand, 2> m_hands;
    std::array<Look, 2> m_looks;
    std::unordered_map<ObjectId, Eigen::Isometry3d> m_parts;
    struct Homing
    {
        Eigen::Isometry3d from;
        double time = 0.0;
    };
    std::unordered_map<ObjectId, Homing> m_homing;
};

} // namespace mesh_tools::viewer::headset

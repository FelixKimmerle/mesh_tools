#pragma once

#include "scene_hands.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <array>
#include <optional>

namespace mesh_tools::viewer::headset
{

// A flat panel (a menu) that stands in the room, and what the hands do with it: the ray of a hand is a
// mouse on it, the trigger its button, the stick its wheel; the grip carries it elsewhere, as smoothly as the scene
// (SceneHands::follow()).
class RoomPanel
{
  public:
    static constexpr double width = 0.60; // m

    // `aspect`: width / height.
    explicit RoomPanel(double aspect);

    bool open() const
    {
        return m_open;
    }
    // Facing somebody whose head is there: to the left, beside the scene it changes the look of, or where they
    // had put it the last time.
    void show(const Eigen::Isometry3d& head);
    void close()
    {
        m_open = false;
    }

    struct Pointer
    {
        int hand = 0;
        Eigen::Vector2d at = Eigen::Vector2d::Zero(); // 0..1 from the top left
        bool pressed = false;
        double scroll = 0.0; // lines per second, > 0: towards the top
    };
    // Once per frame. `occupied`: hands that hold something in the scene, `settings`: how what they hold follows them.
    void update(double dt, const Eigen::Isometry3d& head, const std::array<HandState, 2>& hands,
                const std::array<bool, 2>& occupied, const SceneHands::Settings& settings);

    const std::optional<Pointer>& pointer() const
    {
        return m_pointer;
    }
    // This hand points at the panel or carries it: nothing it does is meant for the scene.
    bool has(size_t hand) const
    {
        return m_hands[hand].on || m_hands[hand].carries;
    }
    // Where the hand's ray ends on it (room).
    std::optional<Eigen::Vector3d> target(size_t hand) const
    {
        return m_hands[hand].on ? std::optional(m_hands[hand].target) : std::nullopt;
    }

    // Its middle; x right, y up, z towards the viewer.
    const Eigen::Isometry3d& pose() const
    {
        return m_pose;
    }
    Eigen::Vector2d size() const
    {
        return {width, m_height};
    }

  private:
    struct Hand
    {
        bool on = false;       // points at it
        bool carries = false;  // holds it by the grip
        bool pressed = false;  // the trigger, on the panel
        bool squeezed = false; // the grip, wherever
        bool pulled = false;   // the trigger, wherever
        Eigen::Vector3d target = Eigen::Vector3d::Zero();
        std::optional<Eigen::Vector2d> at;     // smoothed
        std::optional<Eigen::Vector2d> frozen; // while the trigger is being pressed, which moves the hand
        Eigen::Isometry3d grip = Eigen::Isometry3d::Identity();
    };
    struct Carried // by a hand, or let go but still on its way to where the hand was
    {
        size_t hand = 0;
        bool let_go = false;
        Eigen::Isometry3d to = Eigen::Isometry3d::Identity();   // the hand
        Eigen::Isometry3d grip = Eigen::Isometry3d::Identity(); // where the panel follows it
        SceneHands::Motion motion;
    };
    void carry(double dt, const Eigen::Isometry3d& head, const HandState& state, const SceneHands::Settings& settings);

    double m_height;
    bool m_open = false;
    Eigen::Isometry3d m_pose = Eigen::Isometry3d::Identity();
    Eigen::Vector3d m_place; // seen from the viewer, whichever way they look
    std::array<Hand, 2> m_hands;
    std::optional<Carried> m_carried;
    size_t m_last = 1; // the hand that used it last
    std::optional<Pointer> m_pointer;
};

} // namespace mesh_tools::viewer::headset

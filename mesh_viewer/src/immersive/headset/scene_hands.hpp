#pragma once

#include "placement.hpp"
#include "scene/selection.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <unordered_map>
#include <utility>
#include <vector>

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
    bool stick_in = false;                           // the stick is pressed in ...
    bool stick_presses = false; // ... which it can be for the scene: elsewhere that is one of the other buttons
    bool up_down = false;       // these two lie one above the other (Quest, Index): up and down for the hand that flies
    bool menu = false;          // the menu button (Quest: on the left controller)
    bool busy = false;          // with something else than the scene (a menu): it does nothing here, nor points
};

// The part of the scene (a mesh) something was found on: `point` as drawn, scene coordinates.
struct PartHit
{
    ObjectId part = 0;
    Eigen::Vector3d point = Eigen::Vector3d::Zero();
    uint32_t face = 0;  // of the part's FaceGeometry
    uint32_t block = 0; // the element the face belongs to
    uint64_t cell = 0;
};

// What the hands can find in the scene as it is drawn (moved parts included), scene coordinates.
struct SceneProbe
{
    struct Part
    {
        ObjectId id = 0;
        Eigen::Vector3d center = Eigen::Vector3d::Zero(); // bounding sphere
        double radius = 0.0;
    };
    Eigen::Vector3d center = Eigen::Vector3d::Zero(); // bounding sphere of all parts in their own places
    double radius = 0.0;                              // 0: empty scene
    std::vector<Part> parts;                          // what is shown, each in its own place
    // The first surface from `origin` along the unit vector `direction`.
    std::function<std::optional<PartHit>(const Eigen::Vector3d& origin, const Eigen::Vector3d& direction)> ray;
    // A surface within `reach` of `point`.
    std::function<std::optional<PartHit>(const Eigen::Vector3d& point, double reach)> touch;

    const Part* part(ObjectId id) const
    {
        const auto it = std::find_if(parts.begin(), parts.end(), [&](const Part& p) { return p.id == id; });
        return it == parts.end() ? nullptr : &*it;
    }
};

// Moving around and in the scene with two hand controllers.
//
//   Grip      holds the whole scene, near or far, as if it were stuck to the hand. From afar, pulling the
//             hand back brings it closer.
//             Its stick meanwhile: up / down larger / smaller around the hand, left / right turns it.
//             A scene that is kept level (Settings) is dragged by the ground that is pointed at, by somebody who
//             stands in it, and cannot roll with the hand: twisting the wrist turns it like a knob.
//   2 grips   hold it at two points: pulling them apart enlarges it.
//   Trigger   pressed shortly: a click on what the hand points at or touches. Held: takes the part (mesh)
//             out. Far away it waits for a flick of the wrist or a pull, and comes flying.
//   Stick     of one hand: to fly where that hand points, the faster the further away that is. Of the
//             other: left / right turns what it points at around itself (see turned_by()), or the viewer (in
//             steps) when they stand in the scene; up / down enlarges around the place pointed at.
//             While that other one is pressed in, the first one turns the object every way: left / right as above,
//             up / down around a horizontal axis across the view. Only pressed in: Feedback::stick_click.
//   A         puts the scene in front of the viewer again; B takes back what was done last. The same two
//             buttons of the hand that flies: down and up (HandState::up_down).
//
// What is held follows the hand without its trembling (Settings::smoothing), or like something heavy that glides on
// for a moment after it was let go (Smooths::EveryMovement). When somebody stops in a narrow place
// inside the scene, it grows around them (Settings::grow_inside): as seen from there, the picture stays the same, but
// with walls right before their eyes, every small mistake about where their head is would shake it.
//
// A part let go near its place slips back into it. Plain math on poses, no OpenXR: see headset_test.cpp.
class SceneHands
{
  public:
    enum class Smooths
    {
        Trembling,     // what is held keeps still in a trembling hand, and stays with one that moves
        EveryMovement, // it starts and stops softly, always a bit behind the hand
    };
    struct Settings
    {
        float size = 0.7f; // diameter of the scene when it is put in front of the viewer, m
        // For maps and other places to stand in: the scene is upright, with the axis up that was nearest to that when
        // this was switched on. Off, it turns with the hands in every direction, whatever it is.
        bool keep_level = false;
        float turn_step = 30.0f;  // degrees
        float speed = 1.0f;       // of the sticks
        bool swap_sticks = false; // the right one flies, the left one turns and enlarges
        // Of the hands' movements while they hold something; 0: none. Trembling: above 3, movements count as trembling
        // that are larger than any hand trembles.
        float smoothing = 1.0f;
        Smooths smooths = Smooths::Trembling;
        bool grow_inside = true;

        bool operator==(const Settings&) const = default;
    };

    // Something that a hand holds follows it from pose to pose, as the settings say. Smooths::EveryMovement: it has
    // this speed then.
    struct Motion
    {
        Eigen::Vector3d speed = Eigen::Vector3d::Zero(); // m/s
        Eigen::Vector3d turn = Eigen::Vector3d::Zero();  // around these axes, rad/s
    };
    static Eigen::Isometry3d follow(double dt, const Settings& settings, const Eigen::Isometry3d& now,
                                    const Eigen::Isometry3d& hand, Motion& motion);
    // It goes on for a moment after it was let go, until it is where the hand was.
    static bool glides(const Settings& settings)
    {
        return settings.smooths == Smooths::EveryMovement && settings.smoothing > 0.0f;
    }
    // m, rad: so close to the hand that it need not go on
    static bool arrived(const Eigen::Isometry3d& now, const Eigen::Isometry3d& hand);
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
        std::optional<Eigen::Vector3d> target; // its ray ends here (room)
        std::optional<PartHit> hit;            // what it points at or touches
        bool scene = false;                    // Holding: the whole scene
    };

    struct Click
    {
        std::optional<PartHit> hit; // none: beside the scene
    };
    struct Feedback
    {
        std::array<float, 2> pulse{}; // vibration, 0: none
        std::optional<Click> click;
        bool stick_click = false; // the stick that turns was pressed in, and no stick turned the object meanwhile
    };
    // Once per frame. `dt`: seconds since the last one.
    Feedback update(double dt, const Eigen::Isometry3d& head, const std::array<HandState, 2>& hands,
                    const SceneProbe& probe);

    const Placement& placement() const
    {
        return m_placement;
    }
    // In front of somebody whose head is there, facing them as `facing` says (upright_as_seen()).
    void place(const Eigen::Isometry3d& head, const Eigen::Quaterniond& facing, const SceneProbe& probe);
    // The same with a short animation, as A / X does.
    void bring_back(const Eigen::Isometry3d& head, const SceneProbe& probe);
    // With `scale` meters per unit: in front of the viewer, or around them, standing on it, if it is large.
    void true_size(double scale, const Eigen::Isometry3d& head, const SceneProbe& probe);
    // Around the viewer, so large that they have space: they are where they are in the scene if that is inside of it,
    // else in its widest hollow. Without one (a landscape), they stand on it.
    void go_inside(const Eigen::Isometry3d& head, const SceneProbe& probe);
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
        std::erase_if(m_part_trips, [&](const auto& p) { return !m_parts.contains(p.first); });
        for (State& s : m_history)
        {
            std::erase_if(s.parts, [&](const auto& p) { return gone(p.first); });
        }
    }

    // Takes back the last movement (of the scene or parts). False: there is nothing to take back.
    bool undo(const SceneProbe& probe);
    void forget_history()
    {
        m_history.clear();
    }

    bool can_undo() const
    {
        return !m_history.empty();
    }
    // This hand holds something, or is about to.
    bool occupied(size_t hand) const
    {
        return m_hands[hand].phase != Phase::Free;
    }

    const std::array<Look, 2>& looks() const
    {
        return m_looks;
    }
    // While the scene is made larger or smaller: around which point (room), and with which hands.
    struct Zoom
    {
        Eigen::Vector3d pivot = Eigen::Vector3d::Zero();
        std::array<bool, 2> hands{};
    };
    const std::optional<Zoom>& zoom() const
    {
        return m_zoom;
    }
    // Meshes that are no further apart than this, times the sum of their radii, belong together.
    static constexpr double together = 2.0;
    // Meshes that lie together, as they are drawn: the bounding sphere, in the scene. Usually that is all of it. There
    // are several if meshes lie far apart (from files with different coordinates), or were taken out.
    struct Thing
    {
        Eigen::Vector3d center = Eigen::Vector3d::Zero();
        double radius = 0.0;
        std::vector<ObjectId> parts;
        bool moved = false; // one of them is not in its own place
    };
    // What a stick of this hand turns, around itself: what the hand points at, else what the viewer looks at. None:
    // they stand in the scene, and turn themselves.
    std::optional<Thing> turned_by(const HandState& hand, const Eigen::Isometry3d& head, const SceneProbe& probe) const;
    // While a stick turns it (in the room).
    struct Turning
    {
        Eigen::Vector3d center = Eigen::Vector3d::Zero();
        double radius = 0.0;
        Eigen::Vector3d axis = Eigen::Vector3d::UnitY(); // through the center
    };
    const std::optional<Turning>& turning() const
    {
        return m_turning;
    }
    // Size of the scene relative to `settings.size`.
    double magnification(const SceneProbe& probe) const;
    // How fast a scene around the viewer goes past them because of a stick, 0..1 (see Tunnel).
    double motion() const
    {
        return m_motion;
    }
    // The scene is an object beside the viewer, rather than a place they are in.
    bool is_object(const Eigen::Isometry3d& head, const SceneProbe& probe) const;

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
    // Something held from afar.
    struct Far
    {
        Eigen::Vector3d point = Eigen::Vector3d::Zero(); // that is pointed at, scene
        bool ground = false;                             // below the hand, in a place: dragged along the ground
        double pull = 0.0;                               // m, still to do (smoothed)
    };
    struct Hand
    {
        Phase phase = Phase::Free;
        ObjectId part = 0; // what it has: 0 the whole scene
        bool squeezed = false, triggered = false, primary = false, secondary = false;
        bool tracked = false;
        // last frame's: as reported, and as what it holds follows it
        Eigen::Isometry3d seen_grip = Eigen::Isometry3d::Identity();
        Eigen::Isometry3d seen_aim = Eigen::Isometry3d::Identity();
        Eigen::Isometry3d grip = Eigen::Isometry3d::Identity();
        Eigen::Isometry3d aim = Eigen::Isometry3d::Identity();
        Motion motion;          // of `grip`
        std::optional<Far> far; // holding the scene
        double twisted = 0.0;   // since then, around the ray
        // a trigger that may become a click
        std::optional<PartHit> pressed_on;
        std::optional<Eigen::Isometry3d> part_before; // where the part was (none: at its own place)
        Eigen::Vector3d pressed_at = Eigen::Vector3d::Zero();
        double pressed_for = 0.0;
        bool may_click = false;
        double flick = 0.0, pull = 0.0;                  // rad/s upwards, m/s backwards; smoothed
        Eigen::Vector3d point = Eigen::Vector3d::Zero(); // armed, flying: the point aimed at, in its part's own place
        Eigen::Vector3d from = Eigen::Vector3d::Zero();  // flying: where it started, room
        Eigen::Vector3d to = Eigen::Vector3d::Zero();    // and goes (the hand, while it is held)
        double time = 0.0, duration = 0.0;
        bool let_go = false; // flying, but the button was released
        // its stick
        enum class Axis
        {
            None,
            Turn,
            Zoom,
            Fly,
            EveryWay,
        } axis = Axis::None;          // until it is back in the middle
        double on_axis = 0.0;         // for so long, s
        bool stick_in = false;        // pressed in: the stick of the other hand turns every way
        bool may_stick_click = false; // but it did not since then
        bool stick_rests = false;     // pressed in: does nothing else until it is back in the middle
        Eigen::Vector3d across = Eigen::Vector3d::Zero(); // EveryWay: up / down is around this axis, room
        bool stepped = false;                             // Turn: the step is done
        bool pushed = false;                              // since when `thing` is known
        std::optional<Thing> thing;                       // turned_by(), when the stick left the middle
        Eigen::Vector3d pivot = Eigen::Vector3d::Zero();  // Zoom: scene
        double distance = 0.0;                            // flying about: smoothed, 0: not yet
        Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    };
    using Parts = std::unordered_map<ObjectId, Eigen::Isometry3d>;
    struct State
    {
        Placement placement;
        Parts parts;
        bool untouched = false;
    };

    // The rotation that is the smallest turn away and has one of the scene's axes upright; that axis.
    std::pair<Eigen::Quaterniond, Eigen::Vector3d> straightened() const;
    bool in_reach(const Eigen::Vector3d& room, const SceneProbe& probe) const;
    // Without those the hands hold.
    std::vector<Thing> things(const SceneProbe& probe) const;
    // In the scene: of the whole scene, or of the largest thing in it, if something was moved.
    Eigen::Vector3d middle(const SceneProbe& probe) const;
    bool beside(const Eigen::Isometry3d& head, const Eigen::Vector3d& center, double radius) const; // see is_object()
    bool stands_in(const Eigen::Isometry3d& head, const Thing& thing, const SceneProbe& probe) const;
    Eigen::Isometry3d part_pose(ObjectId part) const;
    Eigen::Vector3d drawn(const Hand& hand) const; // Hand::point as drawn, room
    std::optional<PartHit> pointed_at(const HandState& state, const SceneProbe& probe) const;
    bool holds_scene(size_t i) const
    {
        return m_hands[i].phase == Phase::Holding && m_hands[i].part == 0;
    }
    void press_grip(int i, const HandState& state, const Eigen::Isometry3d& head, const SceneProbe& probe,
                    Feedback& feedback);
    void press_trigger(int i, const HandState& state, const SceneProbe& probe, Feedback& feedback);
    // `calm`: see smoothed().
    void release(int i, const HandState& state, const HandState& calm, const SceneProbe& probe, Feedback& feedback);
    // Takes the thing out of this hand: back into its place, if it is near.
    void let_part_go(ObjectId part, const SceneProbe& probe, float& pulse);
    // How long a hand is followed with a delay (time constant, s) that is `off` away from what it holds. `trembling`:
    // how far it does so without meaning it.
    static double delay(const Settings& settings, double off, double trembling);
    HandState smoothed(double dt, Hand& hand, const HandState& state) const;
    // `pulls`: how far each hand was pulled towards the viewer, m.
    void hold_scene(double dt, const std::array<HandState, 2>& hands, const std::array<double, 2>& pulls,
                    const SceneProbe& probe);
    void hold_scene(Hand& hand, double dt, const HandState& state, double pull); // by one hand
    void glide(double dt, const Placement& before, const SceneProbe& probe, Feedback& feedback);
    void drag_from_afar(Hand& hand, double dt, const HandState& state, double pull);
    void level_out(double dt, const Eigen::Isometry3d& head, const SceneProbe& probe);
    void hold_part(Hand& hand, const HandState& state, const Placement& before);
    void fetch(int i, double dt, const HandState& state, Feedback& feedback);
    void use_sticks(double dt, const std::array<HandState, 2>& hands, const Eigen::Isometry3d& head,
                    const SceneProbe& probe, Feedback& feedback);
    void fly_about(Hand& hand, double dt, const HandState& state, const Eigen::Isometry3d& head,
                   const SceneProbe& probe);
    double room_above_and_below(const std::optional<Thing>& thing, const Eigen::Isometry3d& head,
                                const SceneProbe& probe) const;
    // The hand that flies; its two buttons are up and down.
    bool flies(size_t hand) const
    {
        return (hand == 0) != settings.swap_sticks;
    }
    double limited(double factor, const SceneProbe& probe) const;
    void look(int i, const HandState& state, const SceneProbe& probe, Feedback& feedback);

    // How far it is from `at` (scene) to what is around it, in the scene's units. None: that place is not inside.
    static std::optional<double> space_around(const Eigen::Vector3d& at, const SceneProbe& probe);
    void grow_around(const Eigen::Vector3d& head, const SceneProbe& probe);

    void remember(); // before something moves
    // `center` (scene) moves on a straight line.
    void travel(const Placement& to, bool untouched, const Eigen::Vector3d& center);
    void send_part(ObjectId part, const std::optional<Eigen::Isometry3d>& to); // none: to its own place
    void move_travellers(double dt);
    void arrive(); // at once, before somebody takes over
    Placement in_front(double scale, const Eigen::Quaterniond& rotation, const Eigen::Isometry3d& head,
                       const SceneProbe& probe) const;

    Placement m_placement;
    Eigen::Quaterniond m_facing = Eigen::Quaterniond::Identity();
    bool m_untouched = true;
    bool m_level = false; // Settings::keep_level of the last frame
    std::array<Hand, 2> m_hands;
    std::optional<Eigen::Vector3d> m_head; // last frame's
    std::array<Look, 2> m_looks;
    Parts m_parts;
    struct PartTrip
    {
        Eigen::Isometry3d from;
        std::optional<Eigen::Isometry3d> to;
        double time = 0.0;
    };
    std::unordered_map<ObjectId, PartTrip> m_part_trips;
    struct Trip
    {
        Placement from, to;
        Eigen::Vector3d center = Eigen::Vector3d::Zero(); // moves on a straight line; scene
        bool untouched = false;
        double time = 0.0;
    };
    std::optional<Trip> m_trip;
    // Let go, but still on its way to where the hand was: as if the hand stayed there (Smooths::EveryMovement).
    struct Gliding
    {
        Hand hand;
        HandState state;
    };
    std::optional<Gliding> m_gliding;
    std::vector<State> m_history; // the last one last
    double m_since_stick = 1e9;   // s
    bool m_moving = false;        // the hands move the scene
    std::optional<Zoom> m_zoom;
    std::optional<Turning> m_turning;
    double m_motion = 0.0;
};

} // namespace mesh_tools::viewer::headset

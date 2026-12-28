#include "scene_hands.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <utility>

namespace mesh_tools::viewer::headset
{

namespace
{
constexpr double degree = std::numbers::pi / 180.0;
constexpr float press_at = 0.6f, release_at = 0.35f; // analog buttons
constexpr double part_reach = 0.05;                  // m
constexpr double scene_reach = 0.08;                 // m, around the bounding sphere
constexpr double place_size = 2.0;                   // m, radius: larger scenes are places, not objects
constexpr double flick_speed = 2.5;                  // rad/s
constexpr double pull_speed = 0.7;                   // m/s
constexpr double homing_seconds = 0.25;

bool pressed(float value, bool before)
{
    return value > (before ? release_at : press_at);
}

// The part of a turn that is around `axis` (unit vector), as an angle in (-pi, pi].
double twist(const Eigen::Quaterniond& turn, const Eigen::Vector3d& axis)
{
    const double angle = 2.0 * std::atan2(turn.vec().dot(axis), turn.w());
    return std::remainder(angle, 2.0 * std::numbers::pi);
}

Eigen::Quaterniond around(const Eigen::Vector3d& axis, double angle)
{
    return Eigen::Quaterniond(Eigen::AngleAxisd(angle, axis));
}

double smooth(double t)
{
    t = std::clamp(t, 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}
} // namespace

Eigen::Vector3d SceneHands::palm(const HandState& hand)
{
    return hand.grip.translation() - 0.04 * hand.aim.linear().col(2);
}

bool SceneHands::upright(const SceneProbe& probe) const
{
    return settings.upright == Upright::Always ||
           (settings.upright == Upright::WhenLarge && probe.radius * m_placement.scale > place_size);
}

bool SceneHands::in_reach(const Eigen::Vector3d& room, const SceneProbe& probe) const
{
    return probe.radius > 0.0 &&
           (room - m_placement.to_room(probe.center)).norm() < probe.radius * m_placement.scale + scene_reach;
}

Eigen::Isometry3d SceneHands::part_pose(ObjectId part) const
{
    const auto it = m_parts.find(part);
    return it == m_parts.end() ? Eigen::Isometry3d::Identity() : it->second;
}

Eigen::Vector3d SceneHands::drawn(const Hand& hand) const
{
    return m_placement.to_room(hand.part ? part_pose(hand.part) * hand.point : hand.point);
}

double SceneHands::limited(double factor, const SceneProbe& probe) const
{
    const double radius = std::max(probe.radius * m_placement.scale, 1e-12);
    return std::clamp(factor, 0.01 / radius, 2000.0 / radius);
}

void SceneHands::place(const Eigen::Isometry3d& head, const Eigen::Quaterniond& facing, const SceneProbe& probe)
{
    m_facing = facing;
    m_untouched = true;
    for (Hand& h : m_hands)
    {
        h.phase = Phase::Free;
    }
    if (probe.radius <= 0.0)
    {
        return;
    }
    const Eigen::Quaterniond turn = heading(head);
    const double radius = 0.5 * double(settings.size);
    // An arm's length to its front, its middle below the eyes, and not in the floor.
    Eigen::Vector3d middle = head.translation() + turn * Eigen::Vector3d(0.0, 0.0, -(0.45 + radius));
    middle.y() = std::max(head.translation().y() - 0.25 - 0.3 * radius, radius + 0.05);
    m_placement.scale = radius / probe.radius;
    m_placement.rotation = (turn * facing).normalized();
    m_placement.position = middle - m_placement.scale * (m_placement.rotation * probe.center);
}

void SceneHands::return_parts()
{
    for (const auto& [part, pose] : m_parts)
    {
        m_homing.try_emplace(part, Homing{pose});
    }
    for (Hand& h : m_hands)
    {
        if (h.part)
        {
            h.phase = Phase::Free;
        }
    }
}

void SceneHands::press(int i, bool whole, const HandState& state, const SceneProbe& probe, Feedback& feedback)
{
    Hand& hand = m_hands[size_t(i)];
    Hand& other = m_hands[size_t(1 - i)];
    if (probe.radius <= 0.0)
    {
        return;
    }
    const auto start = [&](Phase phase, ObjectId part, float pulse) {
        hand.phase = phase;
        hand.part = part;
        hand.flick = hand.pull = 0.0;
        hand.let_go = false;
        if (part)
        {
            m_homing.erase(part);
            m_parts.try_emplace(part, Eigen::Isometry3d::Identity());
        }
        feedback.pulse[size_t(i)] = std::max(feedback.pulse[size_t(i)], pulse);
    };
    const bool other_has_scene = other.phase != Phase::Free && other.part == 0;
    if (whole && (other_has_scene || (other.squeezed && other.phase == Phase::Free)))
    {
        // both hands: hold it wherever they are
        other.phase = Phase::Holding;
        other.part = 0;
        start(Phase::Holding, 0, 0.5f);
        return;
    }
    if (whole && in_reach(palm(state), probe))
    {
        start(Phase::Holding, 0, 0.5f);
        return;
    }
    if (!whole && probe.touch)
    {
        if (const auto hit = probe.touch(m_placement.to_scene(palm(state)), part_reach / m_placement.scale))
        {
            if (other.part == hit->part) // from one hand to the other
            {
                other.phase = Phase::Free;
            }
            start(Phase::Holding, hit->part, 0.5f);
            return;
        }
    }
    if (probe.ray)
    {
        const Eigen::Vector3d direction = m_placement.rotation.conjugate() * -state.aim.linear().col(2);
        if (const auto hit = probe.ray(m_placement.to_scene(state.aim.translation()), direction))
        {
            if (!whole && other.part == hit->part && other.phase != Phase::Free)
            {
                return; // the other hand has it
            }
            start(Phase::Armed, whole ? 0 : hit->part, 0.3f);
            hand.point = whole ? hit->point : part_pose(hit->part).inverse() * hit->point;
        }
    }
}

void SceneHands::release(int i, const SceneProbe& probe, Feedback& feedback)
{
    Hand& hand = m_hands[size_t(i)];
    if (hand.phase == Phase::Flying)
    {
        hand.let_go = true; // it arrives where the hand was
        return;
    }
    const bool held = hand.phase == Phase::Holding;
    hand.phase = Phase::Free;
    if (!hand.part)
    {
        return;
    }
    if (!held) // aimed at, but it never came
    {
        if (part_pose(hand.part).isApprox(Eigen::Isometry3d::Identity()))
        {
            m_parts.erase(hand.part);
        }
        return;
    }
    // Near its place: back into it.
    const auto it = m_parts.find(hand.part);
    if (it == m_parts.end() || !probe.part_sphere)
    {
        return;
    }
    const auto [center, radius] = probe.part_sphere(hand.part);
    const double off = (it->second * center - center).norm() * m_placement.scale;
    const double turned = Eigen::AngleAxisd(it->second.linear()).angle();
    if (off < std::max(0.05, 0.15 * radius * m_placement.scale) && turned < 25.0 * degree)
    {
        m_homing.insert_or_assign(hand.part, Homing{it->second});
        feedback.pulse[size_t(i)] = std::max(feedback.pulse[size_t(i)], 0.6f);
    }
}

// Turns the scene around `pivot` until it stands upright, if it does not (it was tilted while it was small).
void SceneHands::level_out(double dt, const Eigen::Vector3d& pivot)
{
    const Eigen::Vector3d up = m_placement.rotation * (m_facing.conjugate() * Eigen::Vector3d::UnitY());
    const Eigen::Quaterniond all = Eigen::Quaterniond::FromTwoVectors(up, Eigen::Vector3d::UnitY());
    m_placement.move(pivot, pivot, Eigen::Quaterniond::Identity().slerp(1.0 - std::exp(-dt / 0.15), all));
}

void SceneHands::hold_scene(double dt, const std::array<HandState, 2>& hands, const SceneProbe& probe)
{
    const auto holds = [&](size_t i) { return m_hands[i].phase == Phase::Holding && m_hands[i].part == 0; };
    const auto turn_of = [&](size_t i) {
        return Eigen::Quaterniond(hands[i].grip.linear() * m_hands[i].grip.linear().transpose()).normalized();
    };
    const Eigen::Vector3d up = Eigen::Vector3d::UnitY();
    const bool level = upright(probe);
    if (holds(0) && holds(1))
    {
        const Eigen::Vector3d a0 = m_hands[0].grip.translation(), b0 = m_hands[1].grip.translation();
        const Eigen::Vector3d a1 = hands[0].grip.translation(), b1 = hands[1].grip.translation();
        const Eigen::Vector3d d0 = b0 - a0, d1 = b1 - a1;
        if (d0.norm() < 0.01 || d1.norm() < 0.01)
        {
            return;
        }
        Eigen::Quaterniond turn = Eigen::Quaterniond::Identity();
        if (level)
        {
            if (std::hypot(d0.x(), d0.z()) > 0.03 && std::hypot(d1.x(), d1.z()) > 0.03)
            {
                turn = around(up, std::remainder(std::atan2(d1.x(), d1.z()) - std::atan2(d0.x(), d0.z()),
                                                 2.0 * std::numbers::pi));
            }
        }
        else
        {
            const Eigen::Vector3d axis = d1.normalized();
            const double roll = 0.5 * (twist(turn_of(0), axis) + twist(turn_of(1), axis));
            turn = around(axis, roll) * Eigen::Quaterniond::FromTwoVectors(d0, d1);
        }
        m_placement.move(0.5 * (a0 + b0), 0.5 * (a1 + b1), turn, limited(d1.norm() / d0.norm(), probe));
        if (level)
        {
            level_out(dt, 0.5 * (a1 + b1));
        }
        m_untouched = false;
        return;
    }
    for (size_t i = 0; i < 2; ++i)
    {
        if (holds(i))
        {
            const Eigen::Quaterniond turn = turn_of(i);
            m_placement.move(m_hands[i].grip.translation(), hands[i].grip.translation(),
                             level ? around(up, twist(turn, up)) : turn);
            if (level)
            {
                level_out(dt, hands[i].grip.translation());
            }
            m_untouched = false;
        }
    }
}

// Moves the part with the hand; `before`: the scene's placement in the last frame.
void SceneHands::hold_part(Hand& hand, const HandState& state, const Placement& before)
{
    const Eigen::Quaterniond turn_room(state.grip.linear() * hand.grip.linear().transpose());
    const Eigen::Quaterniond turn = (m_placement.rotation.conjugate() * turn_room * before.rotation).normalized();
    const Eigen::Vector3d from = before.to_scene(hand.grip.translation());
    const Eigen::Vector3d to = m_placement.to_scene(state.grip.translation());
    Eigen::Isometry3d& pose = m_parts[hand.part];
    const Eigen::Quaterniond rotation = (turn * Eigen::Quaterniond(pose.linear())).normalized();
    pose.translation() = to + turn * (pose.translation() - from);
    pose.linear() = rotation.toRotationMatrix();
}

void SceneHands::fly(int i, double dt, const HandState& state, Feedback& feedback)
{
    Hand& hand = m_hands[size_t(i)];
    if (!hand.let_go && state.tracked)
    {
        hand.to = palm(state) - 0.04 * state.aim.linear().col(2);
    }
    hand.time += dt;
    const double t = smooth(hand.time / hand.duration);
    const double distance = (hand.to - hand.from).norm();
    const Eigen::Vector3d at =
        hand.from + t * (hand.to - hand.from) + Eigen::Vector3d::UnitY() * (0.12 * distance * 4.0 * t * (1.0 - t));
    const Eigen::Vector3d step = at - drawn(hand);
    if (hand.part)
    {
        m_parts[hand.part].translation() += m_placement.rotation.conjugate() * step / m_placement.scale;
    }
    else
    {
        m_placement.position += step;
        m_untouched = false;
    }
    if (hand.time >= hand.duration)
    {
        hand.phase = hand.let_go ? Phase::Free : Phase::Holding;
        feedback.pulse[size_t(i)] = std::max(feedback.pulse[size_t(i)], hand.let_go ? 0.0f : 0.9f);
    }
}

void SceneHands::use_stick(Hand& hand, double dt, const HandState& state, const Eigen::Isometry3d& head,
                           const std::array<HandState, 2>& hands, const SceneProbe& probe)
{
    const double x = state.stick.x(), y = state.stick.y();
    if (std::abs(x) < 0.3)
    {
        hand.turned = false;
    }
    if (std::abs(x) > 0.7 && std::abs(x) > std::abs(y) && !hand.turned)
    {
        // The viewer turns to the right: the scene to the left, around them.
        hand.turned = true;
        const double angle = (x > 0.0 ? 1.0 : -1.0) * double(settings.turn_step) * degree;
        m_placement.move(head.translation(), head.translation(), around(Eigen::Vector3d::UnitY(), angle));
        m_untouched = false;
    }
    if (std::abs(y) > 0.2 && std::abs(y) > std::abs(x) && probe.radius > 0.0)
    {
        // Around the hand that holds it, the viewer's feet if they stand in it, else its middle.
        Eigen::Vector3d pivot = m_placement.to_room(probe.center);
        if ((head.translation() - pivot).norm() < probe.radius * m_placement.scale)
        {
            pivot = {head.translation().x(), 0.0, head.translation().z()};
        }
        for (size_t i = 0; i < 2; ++i)
        {
            if (m_hands[i].phase == Phase::Holding && m_hands[i].part == 0)
            {
                pivot = hands[i].grip.translation();
            }
        }
        m_placement.move(pivot, pivot, Eigen::Quaterniond::Identity(), limited(std::exp(1.2 * y * dt), probe));
        if (upright(probe))
        {
            level_out(dt, pivot);
        }
        m_untouched = false;
    }
}

void SceneHands::look(int i, const HandState& state, const SceneProbe& probe, Feedback& feedback)
{
    Hand& hand = m_hands[size_t(i)];
    Look& out = m_looks[size_t(i)];
    const Activity before = out.activity;
    out = {};
    if (!state.tracked)
    {
        return;
    }
    if (hand.phase == Phase::Holding)
    {
        out.activity = Activity::Holding;
        return;
    }
    if (hand.phase == Phase::Armed || hand.phase == Phase::Flying)
    {
        out = {Activity::Armed, (drawn(hand) - state.aim.translation()).norm()};
        return;
    }
    if (in_reach(palm(state), probe))
    {
        out.activity = Activity::InReach;
        if (before == Activity::Idle || before == Activity::Pointing)
        {
            feedback.pulse[size_t(i)] = std::max(feedback.pulse[size_t(i)], 0.15f);
        }
        return;
    }
    if (probe.radius > 0.0 && probe.ray)
    {
        const Eigen::Vector3d direction = m_placement.rotation.conjugate() * -state.aim.linear().col(2);
        const Eigen::Vector3d origin = m_placement.to_scene(state.aim.translation());
        if (const auto hit = probe.ray(origin, direction))
        {
            out = {Activity::Pointing, (hit->point - origin).norm() * m_placement.scale};
        }
    }
}

SceneHands::Feedback SceneHands::update(double dt, const Eigen::Isometry3d& head, const std::array<HandState, 2>& hands,
                                        const SceneProbe& probe)
{
    Feedback feedback;
    dt = std::max(dt, 1e-4);
    const Placement before = m_placement;
    for (Hand& hand : m_hands) // a part can disappear while it is held
    {
        if (hand.part && !m_parts.contains(hand.part))
        {
            hand.phase = Phase::Free;
            hand.part = 0;
        }
    }

    // What the hands hold follows them. A hand that was out of sight picks up where it reappears.
    for (size_t i = 0; i < 2; ++i)
    {
        if (!m_hands[i].tracked && hands[i].tracked)
        {
            m_hands[i].grip = hands[i].grip;
            m_hands[i].aim = hands[i].aim;
        }
    }
    std::array<HandState, 2> seen = hands;
    for (size_t i = 0; i < 2; ++i)
    {
        if (!seen[i].tracked)
        {
            seen[i].grip = m_hands[i].grip;
            seen[i].aim = m_hands[i].aim;
        }
    }
    hold_scene(dt, seen, probe);
    for (int i = 0; i < 2; ++i)
    {
        Hand& hand = m_hands[size_t(i)];
        const HandState& state = seen[size_t(i)];
        if (hand.phase == Phase::Holding && hand.part)
        {
            hold_part(hand, state, before);
        }
        if (hand.phase == Phase::Armed && state.tracked)
        {
            const Eigen::Vector3d ahead = -state.aim.linear().col(2), ahead_before = -hand.aim.linear().col(2);
            const Eigen::Vector3d up = (Eigen::Vector3d::UnitY() - ahead * ahead.y());
            const double blend = 1.0 - std::exp(-dt / 0.02);
            const double turning = up.norm() > 0.1 ? (ahead - ahead_before).dot(up.normalized()) / dt : 0.0;
            const double pulling = (hand.grip.translation() - state.grip.translation()).dot(ahead) / dt;
            hand.flick += blend * (turning - hand.flick);
            hand.pull += blend * (pulling - hand.pull);
            if (hand.flick > flick_speed || hand.pull > pull_speed)
            {
                hand.phase = Phase::Flying;
                hand.from = drawn(hand);
                hand.time = 0.0;
                hand.duration = std::clamp(0.25 + 0.12 * (hand.from - palm(state)).norm(), 0.3, 0.7);
                feedback.pulse[size_t(i)] = 0.4f;
            }
        }
        if (hand.phase == Phase::Flying)
        {
            fly(i, dt, state, feedback);
        }
    }

    for (int i = 0; i < 2; ++i)
    {
        Hand& hand = m_hands[size_t(i)];
        const HandState& state = seen[size_t(i)];
        const bool squeezed = state.tracked ? pressed(state.squeeze, hand.squeezed) : hand.squeezed;
        const bool triggered = state.tracked ? pressed(state.trigger, hand.triggered) : hand.triggered;
        const bool was_squeezed = std::exchange(hand.squeezed, squeezed);
        const bool was_triggered = std::exchange(hand.triggered, triggered);
        if (hand.phase != Phase::Free && !(hand.part ? triggered : squeezed))
        {
            release(i, probe, feedback);
        }
        if (hand.phase == Phase::Free && squeezed && !was_squeezed)
        {
            press(i, /*whole=*/true, state, probe, feedback);
        }
        else if (hand.phase == Phase::Free && triggered && !was_triggered)
        {
            press(i, /*whole=*/false, state, probe, feedback);
        }
        use_stick(hand, dt, state, head, seen, probe);
        if (state.primary && !hand.primary)
        {
            place(head, m_facing, probe);
            feedback.pulse[size_t(i)] = 0.5f;
        }
        if (state.secondary && !hand.secondary && !m_parts.empty())
        {
            return_parts();
            feedback.pulse[size_t(i)] = 0.5f;
        }
        hand.primary = state.primary;
        hand.secondary = state.secondary;
        hand.tracked = state.tracked;
        hand.grip = state.grip;
        hand.aim = state.aim;
    }

    for (auto it = m_homing.begin(); it != m_homing.end();)
    {
        Homing& h = it->second;
        h.time += dt;
        const double t = smooth(h.time / homing_seconds);
        if (t >= 1.0)
        {
            m_parts.erase(it->first);
            it = m_homing.erase(it);
            continue;
        }
        Eigen::Isometry3d& pose = m_parts[it->first];
        pose.linear() = Eigen::Quaterniond(h.from.linear()).slerp(t, Eigen::Quaterniond::Identity()).toRotationMatrix();
        pose.translation() = (1.0 - t) * h.from.translation();
        ++it;
    }

    for (int i = 0; i < 2; ++i)
    {
        look(i, seen[size_t(i)], probe, feedback);
    }
    return feedback;
}

} // namespace mesh_tools::viewer::headset

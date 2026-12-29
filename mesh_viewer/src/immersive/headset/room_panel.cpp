#include "room_panel.hpp"

#include <algorithm>
#include <cmath>

namespace mesh_tools::viewer::headset
{

namespace
{
constexpr double distance_to_viewer = 0.68;        // m
constexpr double to_the_left = 0.5;                // rad
constexpr double below_eyes = 0.16;                // m
constexpr double nearest = 0.02;                   // m
constexpr double freeze_at = 0.15, press_at = 0.5; // of the trigger; released at half of it
constexpr double drag_after = 0.02;                // of the panel's width
constexpr double scroll_speed = 14.0;              // lines per second

// Facing along z with y as far up as possible.
Eigen::Matrix3d upright_facing(const Eigen::Vector3d& z, const Eigen::Matrix3d& before)
{
    Eigen::Vector3d right = Eigen::Vector3d::UnitY().cross(z);
    if (right.norm() < 0.2) // flat on a table
    {
        right = before.col(0) - z * z.dot(before.col(0));
    }
    right.normalize();
    Eigen::Matrix3d out;
    out << right, z.cross(right), z;
    return out;
}
} // namespace

RoomPanel::RoomPanel(double aspect)
    : m_height(width / aspect),
      m_place(-std::sin(to_the_left) * distance_to_viewer, -below_eyes, -std::cos(to_the_left) * distance_to_viewer)
{
}

void RoomPanel::show(const Eigen::Isometry3d& head)
{
    const Eigen::Quaterniond turn = heading(head);
    m_pose.translation() = head.translation() + turn * m_place;
    const Eigen::Vector3d to_eyes = (head.translation() - m_pose.translation()).normalized();
    m_pose.linear() = upright_facing(to_eyes, turn.toRotationMatrix());
    if (!m_open)
    {
        // What the hands were doing goes on where it began; a new press is needed here.
        m_carried.reset();
        for (Hand& hand : m_hands)
        {
            hand = Hand{.squeezed = true, .pulled = true};
        }
    }
    m_open = true;
}

void RoomPanel::carry(double dt, const Eigen::Isometry3d& head, const HandState& state,
                      const SceneHands::Settings& settings)
{
    if (!m_carried->let_go)
    {
        m_carried->to = state.grip;
    }
    const Eigen::Isometry3d grip = SceneHands::follow(dt, settings, m_carried->grip, m_carried->to, m_carried->motion);
    const Eigen::Isometry3d moved = grip * m_carried->grip.inverse() * m_pose;
    m_carried->grip = grip;
    m_pose.translation() = moved.translation();
    m_pose.linear() = upright_facing(moved.linear().col(2), m_pose.linear());
    const Eigen::Vector3d away = m_pose.translation() - state.aim.translation();
    const double push = m_carried->let_go ? 0.0 : 0.8 * double(state.stick.y()) * dt;
    if (std::abs(state.stick.y()) > 0.2f && away.norm() + push > 0.25 && away.norm() + push < 5.0)
    {
        m_pose.translation() += away.normalized() * push;
    }
    m_place = heading(head).conjugate() * (m_pose.translation() - head.translation());
    if (m_carried->let_go && (!SceneHands::glides(settings) || SceneHands::arrived(m_carried->grip, m_carried->to)))
    {
        m_carried.reset();
    }
}

void RoomPanel::update(double dt, const Eigen::Isometry3d& head, const std::array<HandState, 2>& hands,
                       const std::array<bool, 2>& occupied, const SceneHands::Settings& settings)
{
    m_pointer.reset();
    if (!m_open)
    {
        m_carried.reset();
        for (Hand& hand : m_hands)
        {
            hand = {};
        }
        return;
    }
    if (m_carried)
    {
        Carried& c = *m_carried;
        c.let_go = c.let_go || !hands[c.hand].tracked || occupied[c.hand] || hands[c.hand].squeeze <= 0.35f;
        carry(dt, head, hands[c.hand], settings);
    }
    for (size_t i = 0; i < 2; ++i)
    {
        Hand& hand = m_hands[i];
        const HandState& state = hands[i];
        if (!state.tracked || occupied[i])
        {
            hand = Hand{.squeezed = true, .pulled = true};
            continue;
        }
        const bool squeezed = state.squeeze > (hand.squeezed ? 0.35f : 0.6f);
        const bool pulled = double(state.trigger) > (hand.pulled ? 0.5 * press_at : press_at);
        // Where the ray meets it.
        const Eigen::Vector3d from = m_pose.inverse() * state.aim.translation();
        const Eigen::Vector3d ahead = m_pose.linear().transpose() * -state.aim.linear().col(2);
        const double along = ahead.z() < -1e-3 ? -from.z() / ahead.z() : -1.0;
        Eigen::Vector2d at(from.x() + along * ahead.x(), from.y() + along * ahead.y());
        at = {at.x() / width + 0.5, 0.5 - at.y() / m_height};
        const bool inside = along > nearest && at.x() >= 0.0 && at.x() <= 1.0 && at.y() >= 0.0 && at.y() <= 1.0;
        // A button that was pressed elsewhere still belongs there.
        const bool taken = !hand.on && ((squeezed && hand.squeezed) || (pulled && hand.pulled));
        hand.on = along > nearest && !hand.carries && ((inside && !taken) || (hand.on && hand.pressed && pulled));
        if (hand.on)
        {
            hand.at = hand.at ? Eigen::Vector2d(*hand.at + (1.0 - std::exp(-dt / 0.025)) * (at - *hand.at)) : at;
            hand.target = m_pose * Eigen::Vector3d((hand.at->x() - 0.5) * width, (0.5 - hand.at->y()) * m_height, 0.0);
            const bool released = hand.pressed && !pulled; // (where it was pressed, even if the hand moves on already)
            if (double(state.trigger) < freeze_at && !released)
            {
                hand.frozen.reset();
            }
            else if (!hand.frozen && !hand.pressed)
            {
                hand.frozen = hand.at;
            }
            const Eigen::Vector2d sheet(1.0, m_height / width);
            if (hand.frozen && (*hand.frozen - *hand.at).cwiseProduct(sheet).norm() > drag_after && !released)
            {
                hand.frozen.reset(); // dragging
            }
            hand.pressed = pulled && (hand.pressed || !hand.pulled);
            if (squeezed && !hand.squeezed)
            {
                hand.carries = true;
                hand.on = hand.pressed = false;
                m_carried = Carried{.hand = i, .to = state.grip, .grip = state.grip};
            }
        }
        else
        {
            hand.at.reset();
            hand.frozen.reset();
            hand.pressed = false;
        }
        hand.carries = hand.carries && squeezed && m_carried && m_carried->hand == i;
        hand.squeezed = squeezed;
        hand.pulled = pulled;
        hand.grip = state.grip;
    }

    // One mouse for two hands: the one that presses, or else the one that did so last.
    for (size_t i = 0; i < 2; ++i)
    {
        const Hand& other = m_hands[1 - m_last];
        if (other.on && (!m_hands[m_last].on || (other.pressed && !m_hands[m_last].pressed)))
        {
            m_last = 1 - m_last;
        }
    }
    if (const Hand& hand = m_hands[m_last]; hand.on)
    {
        const double stick = hands[m_last].stick.y();
        m_pointer = Pointer{int(m_last), hand.frozen.value_or(*hand.at), hand.pressed,
                            std::abs(stick) > 0.25 ? scroll_speed * stick : 0.0};
    }
}

} // namespace mesh_tools::viewer::headset

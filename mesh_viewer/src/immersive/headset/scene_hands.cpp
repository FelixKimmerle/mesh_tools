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
constexpr double place_size = 2.0;                   // m, radius: larger scenes are places, not objects ...
constexpr double country_size = 5.0;                 // m, ... these also beside their ground
constexpr double small_size = 0.75;                  // m, radius: always an object, also around the viewer's head
constexpr double flick_speed = 2.5;                  // rad/s
constexpr double pull_speed = 0.7;                   // m/s
constexpr double trip_seconds = 0.3;                 // of the scene or a part, by itself
constexpr double click_seconds = 0.5;                // a trigger pressed longer is no click
constexpr double click_movement = 0.025;             // m
constexpr double from_afar = 0.15;                   // m, to what a hand that holds the scene points at
constexpr double steep = 0.35;                       // of a ray to the ground that is dragged (sine)
constexpr double pull_length = 0.3;                  // m; pulling something closer by this brings it to 1/e
constexpr double most_pull = 12.0;                   // times as far as the hand moves
constexpr double knob_rest = 10.0 * degree;          // a wrist turns that much without meaning it
constexpr double stick_rest = 0.2;                   // deflection
constexpr double stick_in_rest = 0.5;                // the same while it is pressed in, which moves it a bit
constexpr double both_sticks = 0.3;                  // s; one is pushed and the other pressed in: at the same time
constexpr double stick_pause = 0.8;                  // s; movements closer together are taken back as one
constexpr double turn_speed = 110.0 * degree;        // per second
constexpr double zoom_speed = 1.2;                   // e-folds per second
constexpr size_t most_history = 60;
constexpr double steady_seconds = 0.2; // a trembling hand is followed with this delay (Settings::smoothing = 1)
constexpr double tremble = 0.005;      // m; a hand that is further away than it trembles is followed faster
constexpr double tremble_turn = 1.0 * degree;
constexpr double calm_hand = 3.0;     // Settings::smoothing: more does not make a trembling hand any calmer
constexpr double soft_seconds = 0.1;  // every movement of a hand arrives so much later (Settings::smoothing = 1)
constexpr double narrow = 1.0;        // m, to the walls: less is enlarged ...
constexpr double spacious = 1.5;      // m, ... to this
constexpr double stand_on = 10.0;     // m, radius of a scene without an inside, to stand on
constexpr double small_hollow = 0.03; // of the scene's radius: a room of a house is not the inside of a city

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

// From the deflection of a stick to a speed: fine near the middle.
double curve(double v)
{
    const double beyond = std::max(std::abs(v) - 0.5 * stick_rest, 0.0) / (1.0 - 0.5 * stick_rest);
    return std::copysign(std::pow(std::min(beyond, 1.0), 1.5), v);
}

double smooth(double t)
{
    t = std::clamp(t, 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

// What is left of an angle without its first part.
double beyond(double angle, double rest)
{
    return std::copysign(std::max(std::abs(angle) - rest, 0.0), angle);
}

// The part of a way that is done in `dt`, with this time constant.
double share(double dt, double seconds)
{
    return seconds > 0.0 ? 1.0 - std::exp(-dt / seconds) : 1.0;
}

// Moves to a target on a spring that does not swing (critically damped), `seconds` behind if the target moves on
// steadily. `way`: from the target to where it is. Exact for every dt.
void spring(double dt, double seconds, Eigen::Vector3d& way, Eigen::Vector3d& speed)
{
    const double rate = 2.0 / seconds, left = std::exp(-rate * dt);
    const Eigen::Vector3d push = (speed + rate * way) * dt;
    speed = left * (speed - rate * push);
    way = left * (way + push);
}

// Up or down: the buttons of the hand that flies.
double lift(const HandState& state)
{
    return state.up_down ? double(state.secondary) - double(state.primary) : 0.0;
}
} // namespace

Eigen::Vector3d SceneHands::palm(const HandState& hand)
{
    return hand.grip.translation() - 0.04 * hand.aim.linear().col(2);
}

std::pair<Eigen::Quaterniond, Eigen::Vector3d> SceneHands::straightened() const
{
    const Eigen::Vector3d up = m_placement.rotation.conjugate() * Eigen::Vector3d::UnitY(); // in the scene
    int axis = 0;
    up.cwiseAbs().maxCoeff(&axis);
    const Eigen::Vector3d nearest = Eigen::Vector3d::Unit(axis) * (up[axis] < 0.0 ? -1.0 : 1.0);
    const Eigen::Quaterniond turn =
        Eigen::Quaterniond::FromTwoVectors(m_placement.rotation * nearest, Eigen::Vector3d::UnitY());
    return {(turn * m_placement.rotation).normalized(), nearest};
}

bool SceneHands::beside(const Eigen::Isometry3d& head, const Eigen::Vector3d& center, double radius) const
{
    // (small ones stay objects when the viewer leans into them)
    radius *= m_placement.scale;
    return radius < small_size ||
           (radius <= place_size && (m_placement.to_room(center) - head.translation()).norm() > radius);
}

bool SceneHands::is_object(const Eigen::Isometry3d& head, const SceneProbe& probe) const
{
    return beside(head, probe.center, probe.radius);
}

bool SceneHands::in_reach(const Eigen::Vector3d& room, const SceneProbe& probe) const
{
    const auto near = [&](const Eigen::Vector3d& center, double radius) {
        return (room - m_placement.to_room(center)).norm() < radius * m_placement.scale + scene_reach;
    };
    return probe.radius > 0.0 &&
           (near(probe.center, probe.radius) || std::any_of(m_parts.begin(), m_parts.end(), [&](const auto& moved) {
                const SceneProbe::Part* part = probe.part(moved.first);
                return part && near(moved.second * part->center, part->radius);
            }));
}

std::vector<SceneHands::Thing> SceneHands::things(const SceneProbe& probe) const
{
    struct Ball
    {
        ObjectId id;
        Eigen::Vector3d center;
        double radius;
        bool moved;
    };
    const auto held = [&](ObjectId id) {
        return std::any_of(m_hands.begin(), m_hands.end(), [&](const Hand& hand) {
            return hand.part == id && (hand.phase == Phase::Holding || hand.phase == Phase::Flying);
        });
    };
    std::vector<Ball> balls;
    for (const bool also_held : {false, true})
    {
        for (const SceneProbe::Part& part : probe.parts)
        {
            if (also_held || !held(part.id))
            {
                const Eigen::Isometry3d pose = part_pose(part.id);
                balls.push_back({part.id, pose * part.center, part.radius, !pose.matrix().isIdentity(1e-9)});
            }
        }
        if (!balls.empty())
        {
            break;
        }
    }
    // The large ones first: most of the others lie at one of those.
    std::sort(balls.begin(), balls.end(), [](const Ball& a, const Ball& b) { return a.radius > b.radius; });
    std::vector<std::vector<Ball>> groups;
    for (const Ball& ball : balls)
    {
        // (what was taken out belongs to something else only if it touches that)
        const auto belongs = [&](const std::vector<Ball>& group) {
            return std::any_of(group.begin(), group.end(), [&](const Ball& other) {
                const double far = (ball.moved || other.moved ? 1.0 : together) * (ball.radius + other.radius);
                return (ball.center - other.center).norm() < far;
            });
        };
        std::vector<Ball> joined{ball};
        std::erase_if(groups, [&](const std::vector<Ball>& group) {
            if (!belongs(group))
            {
                return false;
            }
            joined.insert(joined.end(), group.begin(), group.end());
            return true;
        });
        groups.push_back(std::move(joined));
    }
    std::vector<Thing> out;
    for (const std::vector<Ball>& group : groups)
    {
        // (as Scene::bounds() does it)
        Eigen::AlignedBox3d box;
        Thing thing;
        for (const Ball& ball : group)
        {
            box.extend(Eigen::Vector3d(ball.center.array() - ball.radius));
            box.extend(Eigen::Vector3d(ball.center.array() + ball.radius));
            thing.parts.push_back(ball.id);
            thing.moved = thing.moved || ball.moved;
        }
        thing.center = box.center();
        for (const Ball& ball : group)
        {
            thing.radius = std::max(thing.radius, (ball.center - thing.center).norm() + ball.radius);
        }
        out.push_back(std::move(thing));
    }
    if (out.empty() || (out.size() == 1 && !out[0].moved && out[0].parts.size() == probe.parts.size()))
    {
        const std::vector<ObjectId> all = out.empty() ? std::vector<ObjectId>() : std::move(out[0].parts);
        out.assign(1, Thing{probe.center, probe.radius, all, false});
    }
    return out;
}

Eigen::Vector3d SceneHands::middle(const SceneProbe& probe) const
{
    if (m_parts.empty())
    {
        return probe.center;
    }
    const std::vector<Thing> all = things(probe);
    const auto larger = [](const Thing& a, const Thing& b) {
        return a.radius != b.radius ? a.radius < b.radius : a.moved && !b.moved;
    };
    return std::max_element(all.begin(), all.end(), larger)->center;
}

bool SceneHands::stands_in(const Eigen::Isometry3d& head, const Thing& thing, const SceneProbe& probe) const
{
    const double radius = thing.radius * m_placement.scale;
    if (radius < small_size || (m_placement.to_room(thing.center) - head.translation()).norm() > radius)
    {
        return false;
    }
    if (radius > country_size)
    {
        return true;
    }
    // Beside a box or a long thing one is in its bounding sphere, but not in it.
    const Eigen::Vector3d at = m_placement.to_scene(head.translation());
    const Eigen::Vector3d down = m_placement.rotation.conjugate() * -Eigen::Vector3d::UnitY();
    return space_around(at, probe) || (radius > place_size && probe.ray && probe.ray(at, down));
}

std::optional<SceneHands::Thing> SceneHands::turned_by(const HandState& hand, const Eigen::Isometry3d& head,
                                                       const SceneProbe& probe) const
{
    if (probe.radius <= 0.0)
    {
        return std::nullopt;
    }
    std::vector<Thing> all = things(probe);
    if (std::any_of(all.begin(), all.end(), [&](const Thing& thing) { return stands_in(head, thing, probe); }))
    {
        return std::nullopt;
    }
    if (all.size() > 1 && hand.tracked)
    {
        std::optional<PartHit> hit;
        if (probe.touch)
        {
            hit = probe.touch(m_placement.to_scene(palm(hand)), part_reach / m_placement.scale);
        }
        if (hit || (hit = pointed_at(hand, probe)))
        {
            for (Thing& thing : all)
            {
                if (std::find(thing.parts.begin(), thing.parts.end(), hit->part) != thing.parts.end())
                {
                    return std::move(thing);
                }
            }
        }
    }
    // What is nearest to the middle of the view, for its size.
    const Eigen::Vector3d gaze = head.linear() * Eigen::Vector3d(0.0, -0.18, -1.0).normalized();
    const auto off = [&](const Thing& thing) {
        const Eigen::Vector3d way = m_placement.to_room(thing.center) - head.translation();
        const double wide = std::asin(std::min(1.0, thing.radius * m_placement.scale / std::max(way.norm(), 1e-9)));
        return std::acos(std::clamp(way.stableNormalized().dot(gaze), -1.0, 1.0)) / std::max(wide, 1.0 * degree);
    };
    return std::move(
        *std::min_element(all.begin(), all.end(), [&](const Thing& a, const Thing& b) { return off(a) < off(b); }));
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

std::optional<PartHit> SceneHands::pointed_at(const HandState& state, const SceneProbe& probe) const
{
    if (probe.radius <= 0.0 || !probe.ray)
    {
        return std::nullopt;
    }
    return probe.ray(m_placement.to_scene(state.aim.translation()),
                     m_placement.rotation.conjugate() * -state.aim.linear().col(2));
}

double SceneHands::limited(double factor, const SceneProbe& probe) const
{
    const double radius = std::max(probe.radius * m_placement.scale, 1e-12);
    return std::clamp(factor, 0.01 / radius, 2000.0 / radius);
}

double SceneHands::magnification(const SceneProbe& probe) const
{
    return 2.0 * probe.radius * m_placement.scale / double(settings.size);
}

// =============================================================================
// Placing the scene, taking things back
// =============================================================================

// An arm's length to its front, its middle below the eyes, and not in the floor.
Placement SceneHands::in_front(double scale, const Eigen::Quaterniond& rotation, const Eigen::Isometry3d& head,
                               const SceneProbe& probe) const
{
    const double radius = scale * probe.radius;
    Eigen::Vector3d at = head.translation() + heading(head) * Eigen::Vector3d(0.0, 0.0, -(0.45 + radius));
    at.y() = std::max(head.translation().y() - 0.25 - 0.3 * radius, radius + 0.05);
    Placement out;
    out.scale = scale;
    out.rotation = rotation;
    out.position = at - scale * (out.rotation * middle(probe));
    return out;
}

void SceneHands::place(const Eigen::Isometry3d& head, const Eigen::Quaterniond& facing, const SceneProbe& probe)
{
    arrive();
    m_facing = facing;
    m_untouched = true;
    for (Hand& h : m_hands)
    {
        h.phase = Phase::Free;
    }
    if (probe.radius > 0.0)
    {
        m_placement =
            in_front(0.5 * double(settings.size) / probe.radius, (heading(head) * m_facing).normalized(), head, probe);
    }
}

void SceneHands::bring_back(const Eigen::Isometry3d& head, const SceneProbe& probe)
{
    if (probe.radius > 0.0)
    {
        arrive();
        remember();
        travel(
            in_front(0.5 * double(settings.size) / probe.radius, (heading(head) * m_facing).normalized(), head, probe),
            /*untouched=*/true, middle(probe));
    }
}

void SceneHands::true_size(double scale, const Eigen::Isometry3d& head, const SceneProbe& probe)
{
    if (probe.radius <= 0.0)
    {
        return;
    }
    arrive();
    remember();
    scale = std::clamp(scale, 0.01 / probe.radius, 2000.0 / probe.radius);
    const bool around = scale * probe.radius > 0.75 * place_size;
    Placement to = in_front(scale, around ? straightened().first : m_placement.rotation, head, probe);
    if (around)
    {
        // The viewer's feet are on its surface.
        const Eigen::Vector3d up = to.rotation.conjugate() * Eigen::Vector3d::UnitY();
        Eigen::Vector3d ground = probe.center;
        if (const auto hit = probe.ray ? probe.ray(probe.center + 1.5 * probe.radius * up, -up) : std::nullopt)
        {
            ground = hit->point;
        }
        const Eigen::Vector3d feet(head.translation().x(), 0.0, head.translation().z());
        to.position = feet - scale * (to.rotation * ground);
    }
    travel(to, /*untouched=*/false, middle(probe));
}

std::optional<double> SceneHands::space_around(const Eigen::Vector3d& at, const SceneProbe& probe)
{
    if (probe.radius <= 0.0 || !probe.ray)
    {
        return std::nullopt;
    }
    // To the faces and corners of a cube. A place is inside if most ways out of it are blocked: hollows have openings.
    std::array<double, 14> distances;
    size_t hits = 0;
    const auto measure = [&](const Eigen::Vector3d& way) {
        if (const auto hit = probe.ray(at, way))
        {
            distances[hits++] = (hit->point - at).norm();
        }
    };
    for (const double side : {-1.0, 1.0})
    {
        for (int axis = 0; axis < 3; ++axis)
        {
            measure(side * Eigen::Vector3d::Unit(axis));
        }
        for (int corner = 0; corner < 4; ++corner)
        {
            measure(Eigen::Vector3d(side, corner & 1 ? 1.0 : -1.0, corner & 2 ? 1.0 : -1.0).normalized());
        }
    }
    if (hits < 11)
    {
        return std::nullopt;
    }
    std::sort(distances.begin(), distances.begin() + std::ptrdiff_t(hits));
    return distances[distances.size() / 3]; // a third of what is around is nearer
}

void SceneHands::grow_around(const Eigen::Vector3d& head, const SceneProbe& probe)
{
    const Eigen::Vector3d at = m_placement.to_scene(head);
    const std::optional<double> space = space_around(at, probe);
    if (!space || *space * m_placement.scale >= narrow)
    {
        return;
    }
    Placement to = m_placement;
    to.move(head, head, Eigen::Quaterniond::Identity(),
            limited(spacious / std::max(*space * m_placement.scale, 1e-9), probe));
    travel(to, /*untouched=*/false, at);
}

void SceneHands::go_inside(const Eigen::Isometry3d& head, const SceneProbe& probe)
{
    if (probe.radius <= 0.0)
    {
        return;
    }
    arrive();
    const auto hollow = [&](const Eigen::Vector3d& p) {
        return !probe.touch || !probe.touch(p, 1e-6 * probe.radius); // (it also finds what is solid there)
    };
    Eigen::Vector3d at = m_placement.to_scene(head.translation());
    std::optional<double> space = space_around(at, probe);
    if (!space || !hollow(at))
    {
        // The widest place on a grid, then on finer ones around it. In something solid only if there is no hollow.
        space.reset();
        double best = 0.0;
        const auto search = [&](const Eigen::Vector3d& middle, double half, int steps) {
            for (int i = 0; i < steps * steps * steps; ++i)
            {
                const Eigen::Vector3d cell(i % steps, i / steps % steps, i / (steps * steps));
                const Eigen::Vector3d p = middle + half * (2.0 / (steps - 1) * cell - Eigen::Vector3d::Ones());
                const auto here = (p - probe.center).norm() < probe.radius ? space_around(p, probe) : std::nullopt;
                if (const double worth = here ? *here * (hollow(p) ? 1.0 : 1e-6) : 0.0; worth > best)
                {
                    best = worth;
                    space = here;
                    at = p;
                }
            }
        };
        search(probe.center, probe.radius, 9);
        for (double half = 0.15 * probe.radius; space && half > 0.01 * probe.radius; half *= 0.4)
        {
            search(at, half, 3);
        }
        space = space.value_or(0.0) > small_hollow * probe.radius ? space : std::nullopt;
    }
    if (!space)
    {
        true_size(stand_on / probe.radius, head, probe);
        return;
    }
    remember();
    Placement to = m_placement;
    to.move(m_placement.to_room(at), head.translation(), Eigen::Quaterniond::Identity(),
            limited(std::max(spacious / std::max(*space * m_placement.scale, 1e-9), 1.0), probe));
    travel(to, /*untouched=*/false, at);
}

void SceneHands::remember()
{
    m_since_stick = 1e9;
    if (m_history.size() >= most_history)
    {
        m_history.erase(m_history.begin());
    }
    m_history.push_back({m_placement, m_parts, m_untouched});
}

bool SceneHands::undo(const SceneProbe& probe)
{
    arrive();
    m_since_stick = 1e9; // (what a stick does from now on is a new step)
    for (Hand& h : m_hands)
    {
        h.phase = Phase::Free;
        h.may_click = false;
    }
    const auto pose_in = [](const Parts& parts, ObjectId id) {
        const auto it = parts.find(id);
        return it == parts.end() ? Eigen::Isometry3d(Eigen::Isometry3d::Identity()) : it->second;
    };
    while (!m_history.empty())
    {
        const State last = std::move(m_history.back());
        m_history.pop_back();
        // (a grip that was pressed without a movement, for example, is not worth a step)
        const Placement& to = last.placement;
        const bool moved = (to.to_room(probe.center) - m_placement.to_room(probe.center)).norm() > 2e-3 ||
                           std::abs(std::log(to.scale / m_placement.scale)) > 2e-3 ||
                           to.rotation.angularDistance(m_placement.rotation) > 0.3 * degree;
        std::vector<ObjectId> parts;
        const auto compare = [&](const Parts& some) {
            for (const auto& [id, pose] : some)
            {
                const Eigen::Isometry3d a = pose_in(last.parts, id), b = pose_in(m_parts, id);
                const SceneProbe::Part* const part = probe.part(id);
                const Eigen::Vector3d at = part ? part->center : probe.center;
                if (std::find(parts.begin(), parts.end(), id) == parts.end() &&
                    ((a * at - b * at).norm() * m_placement.scale > 2e-3 ||
                     Eigen::Quaterniond(a.linear()).angularDistance(Eigen::Quaterniond(b.linear())) > 0.3 * degree))
                {
                    parts.push_back(id);
                }
            }
        };
        compare(last.parts);
        compare(m_parts);
        if (!moved && parts.empty())
        {
            continue;
        }
        if (moved)
        {
            travel(to, last.untouched, middle(probe));
        }
        for (const ObjectId id : parts)
        {
            const auto it = last.parts.find(id);
            send_part(id, it == last.parts.end() ? std::nullopt : std::optional(it->second));
        }
        return true;
    }
    return false;
}

void SceneHands::return_parts()
{
    if (m_parts.empty())
    {
        return;
    }
    arrive();
    remember();
    for (const auto& [part, pose] : Parts(m_parts))
    {
        send_part(part, std::nullopt);
    }
    for (Hand& h : m_hands)
    {
        if (h.part)
        {
            h.phase = Phase::Free;
        }
    }
}

void SceneHands::travel(const Placement& to, bool untouched, const Eigen::Vector3d& center)
{
    m_trip = Trip{m_placement, to, center, untouched, 0.0};
    m_untouched = false;
    for (Hand& h : m_hands)
    {
        if (!h.part)
        {
            h.phase = Phase::Free;
        }
    }
}

void SceneHands::send_part(ObjectId part, const std::optional<Eigen::Isometry3d>& to)
{
    m_part_trips.insert_or_assign(
        part, PartTrip{m_parts.try_emplace(part, Eigen::Isometry3d::Identity()).first->second, to, 0.0});
}

void SceneHands::move_travellers(double dt)
{
    if (m_trip)
    {
        Trip& trip = *m_trip;
        trip.time += dt;
        const double t = smooth(trip.time / trip_seconds);
        const Eigen::Vector3d a = trip.from.to_room(trip.center), b = trip.to.to_room(trip.center);
        m_placement.scale = trip.from.scale * std::pow(trip.to.scale / trip.from.scale, t);
        m_placement.rotation = trip.from.rotation.slerp(t, trip.to.rotation).normalized();
        m_placement.position = a + t * (b - a) - m_placement.scale * (m_placement.rotation * trip.center);
        if (trip.time >= trip_seconds)
        {
            m_placement = trip.to;
            m_untouched = trip.untouched;
            m_trip.reset();
        }
    }
    for (auto it = m_part_trips.begin(); it != m_part_trips.end();)
    {
        PartTrip& trip = it->second;
        trip.time += dt;
        const double t = smooth(trip.time / trip_seconds);
        const Eigen::Isometry3d to = trip.to.value_or(Eigen::Isometry3d::Identity());
        if (t >= 1.0)
        {
            if (trip.to)
            {
                m_parts[it->first] = to;
            }
            else
            {
                m_parts.erase(it->first);
            }
            it = m_part_trips.erase(it);
            continue;
        }
        Eigen::Isometry3d& pose = m_parts[it->first];
        pose.linear() =
            Eigen::Quaterniond(trip.from.linear()).slerp(t, Eigen::Quaterniond(to.linear())).toRotationMatrix();
        pose.translation() = (1.0 - t) * trip.from.translation() + t * to.translation();
        ++it;
    }
}

void SceneHands::arrive()
{
    m_gliding.reset(); // it stays where it is
    move_travellers(2.0 * trip_seconds);
}

// =============================================================================
// Holding
// =============================================================================

double SceneHands::delay(const Settings& settings, double off, double trembling)
{
    const double s = settings.smoothing;
    if (settings.smooths == Smooths::EveryMovement)
    {
        return soft_seconds * s;
    }
    // Slow while the hand is where it should be but for its trembling, and next to none when it moves.
    const double wide = trembling * std::max(1.0, (s / calm_hand) * (s / calm_hand));
    return steady_seconds * std::min(s, calm_hand) / (1.0 + (off / wide) * (off / wide));
}

Eigen::Isometry3d SceneHands::follow(double dt, const Settings& settings, const Eigen::Isometry3d& now,
                                     const Eigen::Isometry3d& hand, Motion& motion)
{
    Eigen::Isometry3d out = hand;
    const Eigen::Vector3d way = hand.translation() - now.translation();
    const Eigen::Quaterniond from(now.linear()), to(hand.linear());
    if (glides(settings))
    {
        const double seconds = delay(settings, 0.0, tremble);
        Eigen::Vector3d behind = -way;
        spring(dt, seconds, behind, motion.speed);
        out.translation() = hand.translation() + behind;
        const Eigen::AngleAxisd turn(from * to.conjugate()); // (0 .. 180 degrees)
        Eigen::Vector3d turned = turn.angle() * turn.axis();
        spring(dt, seconds, turned, motion.turn);
        out.linear() =
            (Eigen::AngleAxisd(turned.norm(), turned.stableNormalized()) * to).normalized().toRotationMatrix();
    }
    else
    {
        out.translation() = now.translation() + share(dt, delay(settings, way.norm(), tremble)) * way;
        out.linear() = from.slerp(share(dt, delay(settings, from.angularDistance(to), tremble_turn)), to)
                           .normalized()
                           .toRotationMatrix();
    }
    return out;
}

bool SceneHands::arrived(const Eigen::Isometry3d& now, const Eigen::Isometry3d& hand)
{
    return (hand.translation() - now.translation()).norm() +
               Eigen::Quaterniond(hand.linear()).angularDistance(Eigen::Quaterniond(now.linear())) <
           2e-4;
}

// Where the hand holds what it holds: not quite where it is.
HandState SceneHands::smoothed(double dt, Hand& hand, const HandState& state) const
{
    HandState out = state;
    out.grip = follow(dt, settings, hand.grip, state.grip, hand.motion);
    out.aim = out.grip * (state.grip.inverse() * state.aim);
    return out;
}

void SceneHands::press_grip(int i, const HandState& state, const Eigen::Isometry3d& head, const SceneProbe& probe,
                            Feedback& feedback)
{
    if (probe.radius <= 0.0)
    {
        return;
    }
    Hand& hand = m_hands[size_t(i)];
    arrive();
    if (!holds_scene(size_t(1 - i)))
    {
        remember();
    }
    hand.phase = Phase::Holding;
    hand.part = 0;
    hand.twisted = 0.0;
    hand.far.reset();
    hand.may_click = false;
    feedback.pulse[size_t(i)] = std::max(feedback.pulse[size_t(i)], 0.5f);
    const bool object = is_object(head, probe);
    const bool near = object ? in_reach(palm(state), probe)
                             : probe.touch && probe.touch(m_placement.to_scene(palm(state)), 0.1 / m_placement.scale);
    if (const auto hit = near ? std::nullopt : pointed_at(state, probe))
    {
        if ((m_placement.to_room(hit->point) - state.aim.translation()).norm() > from_afar)
        {
            hand.far = Far{hit->point, !object && settings.keep_level && state.aim.linear().col(2).y() > steep};
        }
    }
}

void SceneHands::press_trigger(int i, const HandState& state, const SceneProbe& probe, Feedback& feedback)
{
    Hand& hand = m_hands[size_t(i)];
    Hand& other = m_hands[size_t(1 - i)];
    hand.may_click = true;
    hand.pressed_for = 0.0;
    hand.pressed_at = state.grip.translation();
    hand.pressed_on.reset();
    if (probe.radius <= 0.0)
    {
        return;
    }
    arrive();
    const auto start = [&](Phase phase, const PartHit& hit, float pulse) {
        hand.phase = phase;
        hand.part = hit.part;
        hand.pressed_on = hit;
        hand.part_before.reset();
        if (const auto it = m_parts.find(hit.part); it != m_parts.end())
        {
            hand.part_before = it->second;
        }
        m_parts.try_emplace(hit.part, Eigen::Isometry3d::Identity());
        hand.flick = hand.pull = 0.0;
        hand.let_go = false;
        feedback.pulse[size_t(i)] = std::max(feedback.pulse[size_t(i)], pulse);
    };
    if (probe.touch)
    {
        if (const auto hit = probe.touch(m_placement.to_scene(palm(state)), part_reach / m_placement.scale))
        {
            remember();
            if (other.part == hit->part) // from one hand to the other
            {
                other.phase = Phase::Free;
            }
            start(Phase::Holding, *hit, 0.5f);
            return;
        }
    }
    if (const auto hit = pointed_at(state, probe))
    {
        if (other.part == hit->part && other.phase != Phase::Free)
        {
            hand.pressed_on = hit; // the other hand has it
            return;
        }
        start(Phase::Armed, *hit, 0.3f);
        hand.point = part_pose(hit->part).inverse() * hit->point;
    }
}

void SceneHands::release(int i, const HandState& state, const HandState& calm, const SceneProbe& probe,
                         Feedback& feedback)
{
    Hand& hand = m_hands[size_t(i)];
    if (hand.phase == Phase::Flying)
    {
        hand.let_go = true; // it arrives where the hand was
        return;
    }
    const bool held = hand.phase == Phase::Holding;
    const bool click = hand.may_click && hand.part;
    hand.phase = Phase::Free;
    const bool glides = held && !click && SceneHands::glides(settings);
    if (glides && (hand.part || !holds_scene(size_t(1 - i))))
    {
        m_gliding = Gliding{hand, state};
        m_gliding->state.grip = hand.seen_grip; // (letting go shakes the hand)
        m_gliding->state.aim = hand.seen_aim;
        m_gliding->hand.grip = calm.grip;
        m_gliding->hand.aim = calm.aim;
        return;
    }
    if (!hand.part)
    {
        // The other hand holds on, and points somewhere else by now.
        return;
    }
    if (!held || click) // aimed at or clicked on: it is where it was
    {
        if (hand.part_before)
        {
            m_parts[hand.part] = *hand.part_before;
        }
        else
        {
            m_parts.erase(hand.part);
        }
        return;
    }
    let_part_go(hand.part, probe, feedback.pulse[size_t(i)]);
}

void SceneHands::let_part_go(ObjectId part, const SceneProbe& probe, float& pulse)
{
    const auto it = m_parts.find(part);
    const SceneProbe::Part* const own = probe.part(part);
    if (it == m_parts.end() || !own)
    {
        return;
    }
    const double off = (it->second * own->center - own->center).norm() * m_placement.scale;
    const double turned = Eigen::AngleAxisd(it->second.linear()).angle();
    if (off < std::max(0.05, 0.15 * own->radius * m_placement.scale) && turned < 25.0 * degree)
    {
        send_part(part, std::nullopt);
        pulse = std::max(pulse, 0.6f);
    }
}

// What was let go goes on to where the hand was.
void SceneHands::glide(double dt, const Placement& before, const SceneProbe& probe, Feedback& feedback)
{
    if (!m_gliding)
    {
        return;
    }
    Hand& hand = m_gliding->hand;
    const HandState calm = smoothed(dt, hand, m_gliding->state);
    if (hand.part && !m_parts.contains(hand.part))
    {
        m_gliding.reset();
        return;
    }
    if (hand.part)
    {
        hold_part(hand, calm, before);
    }
    else
    {
        hold_scene(hand, dt, calm, 0.0);
    }
    hand.grip = calm.grip;
    hand.aim = calm.aim;
    if (arrived(hand.grip, m_gliding->state.grip) && (!hand.far || std::abs(hand.far->pull) < 2e-4))
    {
        const ObjectId part = hand.part;
        m_gliding.reset();
        if (part)
        {
            float pulse = 0.0f; // (the hand is somewhere else by now)
            let_part_go(part, probe, pulse);
        }
    }
}

// Turns the scene until it stands upright, if it does not.
void SceneHands::level_out(double dt, const Eigen::Isometry3d& head, const SceneProbe& probe)
{
    const Eigen::Vector3d up = m_placement.rotation * (m_facing.conjugate() * Eigen::Vector3d::UnitY());
    const Eigen::Quaterniond all = Eigen::Quaterniond::FromTwoVectors(up, Eigen::Vector3d::UnitY());
    const Eigen::Vector3d pivot =
        is_object(head, probe) ? m_placement.to_room(middle(probe)) : Eigen::Vector3d(head.translation());
    m_placement.move(pivot, pivot, Eigen::Quaterniond::Identity().slerp(1.0 - std::exp(-dt / 0.15), all));
}

void SceneHands::hold_scene(double dt, const std::array<HandState, 2>& hands, const std::array<double, 2>& pulls,
                            const SceneProbe& probe)
{
    const auto turn_of = [&](size_t i) {
        return Eigen::Quaterniond(hands[i].grip.linear() * m_hands[i].grip.linear().transpose()).normalized();
    };
    const Eigen::Vector3d up = Eigen::Vector3d::UnitY();
    const bool level = settings.keep_level;
    if (holds_scene(0) && holds_scene(1))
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
        // Between the hands. From afar around what they point at: enlarged around the hands, something far
        // away would go away as much as it grows, and look the same.
        Eigen::Vector3d from = 0.5 * (a0 + b0), to = 0.5 * (a1 + b1);
        if (m_hands[0].far && m_hands[1].far)
        {
            const Eigen::Vector3d at =
                0.5 * (m_placement.to_room(m_hands[0].far->point) + m_placement.to_room(m_hands[1].far->point));
            to = at + (to - from);
            from = at;
        }
        m_placement.move(from, to, turn, limited(d1.norm() / d0.norm(), probe));
        m_zoom = Zoom{to, {true, true}};
        m_untouched = false;
        return;
    }
    for (size_t i = 0; i < 2; ++i)
    {
        if (holds_scene(i))
        {
            hold_scene(m_hands[i], dt, hands[i], pulls[i]);
        }
    }
}

void SceneHands::hold_scene(Hand& hand, double dt, const HandState& state, double pull)
{
    const Eigen::Vector3d up = Eigen::Vector3d::UnitY();
    const bool level = settings.keep_level;
    const Eigen::Quaterniond turn =
        Eigen::Quaterniond(state.grip.linear() * hand.grip.linear().transpose()).normalized();
    const bool ground = hand.far && hand.far->ground;
    if (!ground)
    {
        m_placement.move(hand.grip.translation(), state.grip.translation(), level ? around(up, twist(turn, up)) : turn);
    }
    if (level)
    {
        // Clockwise for the hand is clockwise from above. (a hand that points down has turned it already)
        const Eigen::Vector3d ahead = -state.aim.linear().col(2);
        const double before = beyond(hand.twisted, knob_rest);
        hand.twisted += twist(turn, ahead);
        const double knob = (ground ? 1.0 : 1.0 - std::abs(ahead.y())) * (beyond(hand.twisted, knob_rest) - before);
        const Eigen::Vector3d pivot =
            hand.far ? m_placement.to_room(hand.far->point) : Eigen::Vector3d(state.grip.translation());
        m_placement.move(pivot, pivot, around(up, -knob));
    }
    if (hand.far)
    {
        drag_from_afar(hand, dt, state, pull);
    }
    m_untouched = false;
}

// What a hand that holds the scene by something far away does besides moving and turning it like a near one.
void SceneHands::drag_from_afar(Hand& hand, double dt, const HandState& state, double pull)
{
    Far& far = *hand.far;
    const Eigen::Vector3d at = m_placement.to_room(far.point);
    if (far.ground)
    {
        // The point stays where the ray meets the ground: the scene slides along its own plane.
        const auto on_ground = [&](const Eigen::Isometry3d& aim) -> Eigen::Vector3d {
            Eigen::Vector3d ahead = -aim.linear().col(2);
            ahead.y() = std::min(ahead.y(), -0.7 * steep); // (flatter, and it would be endlessly far away)
            const double height = std::max(aim.translation().y() - at.y(), 0.1);
            return aim.translation() - ahead * (height / ahead.y());
        };
        Eigen::Vector3d step = on_ground(state.aim) - on_ground(hand.aim);
        step.y() = 0.0;
        m_placement.position += step;
        return;
    }
    // Pulling: closer by more than the hand moves, but not so much that its trembling shows.
    far.pull += pull;
    const double now = share(dt, std::max(0.06, delay(settings, far.pull, tremble))) * far.pull;
    far.pull -= now;
    Eigen::Vector3d away = at - state.aim.translation();
    if (std::abs(away.y()) < 0.9 * away.norm())
    {
        away.y() = 0.0; // along the floor, or it would sink into it
    }
    const double distance = away.norm();
    if (distance > pull_length)
    {
        const double step = std::min(now * std::min(distance / pull_length, most_pull), distance - pull_length);
        m_placement.position -= away / distance * step;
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

// A part on its way to the hand.
void SceneHands::fetch(int i, double dt, const HandState& state, Feedback& feedback)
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
    m_parts[hand.part].translation() += m_placement.rotation.conjugate() * (at - drawn(hand)) / m_placement.scale;
    if (hand.time >= hand.duration)
    {
        hand.phase = hand.let_go ? Phase::Free : Phase::Holding;
        feedback.pulse[size_t(i)] = std::max(feedback.pulse[size_t(i)], hand.let_go ? 0.0f : 0.9f);
    }
}

// =============================================================================
// Sticks
// =============================================================================

// How far it is to the scene above or below the viewer.
double SceneHands::room_above_and_below(const std::optional<Thing>& thing, const Eigen::Isometry3d& head,
                                        const SceneProbe& probe) const
{
    if (thing)
    {
        return (m_placement.to_room(thing->center) - head.translation()).norm();
    }
    double nearest = 0.5 * probe.radius * m_placement.scale;
    for (const double way : {-1.0, 1.0})
    {
        const auto hit = probe.ray ? probe.ray(m_placement.to_scene(head.translation()),
                                               m_placement.rotation.conjugate() * (way * Eigen::Vector3d::UnitY()))
                                   : std::nullopt;
        if (hit)
        {
            nearest = std::min(nearest, (m_placement.to_room(hit->point) - head.translation()).norm());
        }
    }
    return nearest;
}

void SceneHands::fly_about(Hand& hand, double dt, const HandState& state, const Eigen::Isometry3d& head,
                           const SceneProbe& probe)
{
    // The further away it is, the faster: it takes the same time to get anywhere.
    double distance = 0.5 * probe.radius * m_placement.scale;
    if (state.stick.cast<double>().norm() <= stick_rest) // only up or down
    {
        distance = room_above_and_below(hand.thing, head, probe);
    }
    else if (const auto hit = pointed_at(state, probe))
    {
        distance = (m_placement.to_room(hit->point) - state.aim.translation()).norm();
    }
    else if (hand.thing)
    {
        distance = std::max((m_placement.to_room(hand.thing->center) - head.translation()).norm(),
                            0.5 * hand.thing->radius * m_placement.scale); // (they may have flown into it)
    }
    distance = std::max(distance, 0.3);
    hand.distance =
        hand.distance > 0.0 ? hand.distance * std::pow(distance / hand.distance, 1.0 - std::exp(-dt / 0.4)) : distance;
    const double speed = double(settings.speed) * std::max(0.5 * hand.distance, 0.6);
    const Eigen::Vector3d ahead = -state.aim.linear().col(2);
    Eigen::Vector3d right = state.aim.linear().col(0);
    right.y() = 0.0;
    const Eigen::Vector3d wish = ahead * (speed * curve(state.stick.y())) +
                                 right.stableNormalized() * (0.5 * speed * curve(state.stick.x())) +
                                 Eigen::Vector3d::UnitY() * (speed * lift(state));
    hand.velocity += (1.0 - std::exp(-dt / 0.1)) * (wish - hand.velocity);
    m_placement.position -= dt * hand.velocity; // the viewer goes there: the scene comes
    m_untouched = false;
}

void SceneHands::use_sticks(double dt, const std::array<HandState, 2>& hands, const Eigen::Isometry3d& head,
                            const SceneProbe& probe, Feedback& feedback)
{
    m_motion = 0.0;
    m_turning.reset();
    m_since_stick += dt;
    const bool holding = holds_scene(0) || holds_scene(1);
    const auto in_use = [&](size_t i) {
        const bool lifts = !holding && flies(i) && !hands[i].busy && lift(hands[i]) != 0.0;
        const bool pushed = hands[i].stick.cast<double>().norm() > stick_rest && !m_hands[i].stick_rests;
        return hands[i].tracked && (pushed || lifts) && probe.radius > 0.0;
    };
    if (in_use(0) || in_use(1))
    {
        arrive();
        if (m_since_stick > stick_pause && !holding)
        {
            remember();
        }
        m_since_stick = 0.0;
    }
    const double turntable = double(settings.speed) * turn_speed * dt;
    // Something small turns like on a turntable. Large things turn slower: their surface comes closer and faster.
    // `spin`: the axis, as long as the stick is pushed (curve()).
    const auto turn = [&](const Thing& thing, const Eigen::Vector3d& spin) {
        const double push = spin.norm();
        if (push <= 0.0)
        {
            return;
        }
        const double radius = thing.radius * m_placement.scale;
        const Eigen::Vector3d pivot = m_placement.to_room(thing.center), axis = spin / push;
        const double slower = std::sqrt(std::min(1.0, place_size / std::max(radius, 1e-9)));
        m_placement.move(pivot, pivot, around(axis, slower * turntable * push));
        m_turning = Turning{pivot, radius, axis};
        m_untouched = false;
        if (!beside(head, thing.center, thing.radius))
        {
            m_motion = std::max(m_motion, std::min(1.0, 1.5 * push));
        }
    };
    const auto to_the_side = [](double x) -> Eigen::Vector3d { return curve(x) * Eigen::Vector3d::UnitY(); };
    // Where the hands hold it, if they do.
    const auto held_at = [&]() -> Eigen::Vector3d {
        const size_t i = holds_scene(0) ? 0 : 1;
        return m_hands[i].far ? m_placement.to_room(m_hands[i].far->point) : hands[i].grip.translation();
    };
    for (size_t i = 0; i < 2; ++i)
    {
        Hand& hand = m_hands[i];
        const HandState& state = hands[i];
        if (!in_use(i))
        {
            hand.axis = Hand::Axis::None;
            hand.on_axis = 0.0;
            hand.stepped = hand.pushed = false;
            hand.distance = 0.0;
            hand.velocity.setZero();
            continue;
        }
        if (!std::exchange(hand.pushed, true)) // (once: the hand may point somewhere else while it turns)
        {
            hand.thing = turned_by(state, head, probe);
        }
        const std::optional<Thing>& thing = hand.thing;
        const double x = state.stick.x(), y = state.stick.y();
        hand.on_axis = hand.axis == Hand::Axis::None ? 0.0 : hand.on_axis + dt;
        if (!holding && flies(i))
        {
            // While the other stick is pressed in: every way around what is seen from outside. Its front follows the
            // stick. (Around somebody the world stays upright, and so does a scene that is kept level.)
            Hand& other = m_hands[1 - i];
            if (other.stick_in && other.stick_rests && thing && std::hypot(x, y) > stick_rest &&
                hand.axis != Hand::Axis::EveryWay && hand.on_axis < both_sticks)
            {
                hand.axis = Hand::Axis::EveryWay;
                other.may_stick_click = false;
                Eigen::Vector3d ahead = m_placement.to_room(thing->center) - head.translation();
                ahead.y() = 0.0;
                hand.across = ahead.norm() > 0.2 ? Eigen::Vector3d(ahead.normalized().cross(Eigen::Vector3d::UnitY()))
                                                 : Eigen::Vector3d(heading(head) * Eigen::Vector3d::UnitX());
            }
            // To the side: around an object that is seen from outside, as with the other stick. (In a scene: a step
            // to the side.)
            HandState flying = state;
            if (thing)
            {
                if (hand.axis == Hand::Axis::None && std::hypot(x, y) > 0.35)
                {
                    hand.axis = std::abs(x) > std::abs(y) ? Hand::Axis::Turn : Hand::Axis::Fly;
                }
                if (hand.axis == Hand::Axis::Turn || hand.axis == Hand::Axis::EveryWay)
                {
                    const bool tilts = hand.axis == Hand::Axis::EveryWay && !settings.keep_level;
                    turn(*thing, to_the_side(x) - (tilts ? curve(y) : 0.0) * hand.across);
                    flying.stick.setZero();
                }
                else if (hand.axis == Hand::Axis::None)
                {
                    flying.stick.x() = 0.0f;
                }
            }
            fly_about(hand, dt, flying, head, probe);
            if (hand.axis != Hand::Axis::Turn && hand.axis != Hand::Axis::EveryWay &&
                !(thing && beside(head, thing->center, thing->radius)))
            {
                const double push = std::hypot(curve(x), curve(y), lift(state));
                m_motion = std::max(m_motion, std::min(1.0, 1.5 * push));
            }
            continue;
        }
        if (hand.axis == Hand::Axis::None && std::hypot(x, y) > 0.35)
        {
            hand.axis = std::abs(x) > std::abs(y) ? Hand::Axis::Turn : Hand::Axis::Zoom;
            if (thing && beside(head, thing->center, thing->radius) &&
                (palm(state) - m_placement.to_room(thing->center)).norm() <
                    thing->radius * m_placement.scale + scene_reach)
            {
                hand.pivot = m_placement.to_scene(palm(state));
            }
            else if (const auto hit = pointed_at(state, probe))
            {
                hand.pivot = hit->point;
            }
            else // the scene, or a place in front of the viewer where they see it well
            {
                hand.pivot =
                    thing
                        ? thing->center
                        : m_placement.to_scene(head.translation() + heading(head) * Eigen::Vector3d(0.0, -0.25, -0.6));
            }
        }
        if (hand.axis == Hand::Axis::Turn)
        {
            // A viewer inside turns themselves, in steps.
            double angle = 0.0;
            Eigen::Vector3d pivot = head.translation();
            if (holding)
            {
                angle = turntable * curve(x);
                pivot = held_at();
            }
            else if (thing)
            {
                turn(*thing, to_the_side(x));
            }
            else if (std::abs(x) > 0.7 && !hand.stepped)
            {
                hand.stepped = true;
                angle = (x > 0.0 ? 1.0 : -1.0) * double(settings.turn_step) * degree;
                feedback.pulse[i] = std::max(feedback.pulse[i], 0.2f);
            }
            else if (std::abs(x) < 0.4)
            {
                hand.stepped = false;
            }
            m_placement.move(pivot, pivot, around(Eigen::Vector3d::UnitY(), angle));
            m_untouched = m_untouched && angle == 0.0;
        }
        else if (hand.axis == Hand::Axis::Zoom)
        {
            const Eigen::Vector3d pivot = holding ? held_at() : m_placement.to_room(hand.pivot);
            m_placement.move(pivot, pivot, Eigen::Quaterniond::Identity(),
                             limited(std::exp(double(settings.speed) * zoom_speed * curve(y) * dt), probe));
            if (!m_zoom)
            {
                m_zoom = Zoom{pivot, {}};
            }
            m_zoom->hands[holding && !holds_scene(i) ? 1 - i : i] = true;
            if (!holding && !(thing && beside(head, thing->center, thing->radius)))
            {
                m_motion = std::max(m_motion, std::min(1.0, 1.5 * std::abs(curve(y))));
            }
            m_untouched = false;
        }
    }
}

// =============================================================================
// Once per frame
// =============================================================================

void SceneHands::look(int i, const HandState& state, const SceneProbe& probe, Feedback& feedback)
{
    Hand& hand = m_hands[size_t(i)];
    Look& out = m_looks[size_t(i)];
    const Activity before = out.activity;
    out = {};
    if (!state.tracked || state.busy)
    {
        return;
    }
    if (hand.phase == Phase::Holding)
    {
        out.activity = Activity::Holding;
        out.scene = hand.part == 0;
        if (out.scene && hand.far)
        {
            out.target = m_placement.to_room(hand.far->point);
        }
        return;
    }
    if (hand.phase == Phase::Armed || hand.phase == Phase::Flying)
    {
        out.activity = Activity::Armed;
        out.target = drawn(hand);
        return;
    }
    if (probe.radius <= 0.0)
    {
        return;
    }
    if (probe.touch)
    {
        out.hit = probe.touch(m_placement.to_scene(palm(state)), part_reach / m_placement.scale);
    }
    if (out.hit)
    {
        out.activity = Activity::InReach;
        if (before == Activity::Idle || before == Activity::Pointing)
        {
            feedback.pulse[size_t(i)] = std::max(feedback.pulse[size_t(i)], 0.15f);
        }
        return;
    }
    if ((out.hit = pointed_at(state, probe)))
    {
        out.activity = Activity::Pointing;
        out.target = m_placement.to_room(out.hit->point);
    }
}

SceneHands::Feedback SceneHands::update(double dt, const Eigen::Isometry3d& head, const std::array<HandState, 2>& hands,
                                        const SceneProbe& probe)
{
    Feedback feedback;
    dt = std::max(dt, 1e-4);
    m_zoom.reset();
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
    std::array<HandState, 2> seen = hands;
    for (size_t i = 0; i < 2; ++i)
    {
        if (!m_hands[i].tracked && seen[i].tracked)
        {
            m_hands[i].grip = m_hands[i].seen_grip = seen[i].grip;
            m_hands[i].aim = m_hands[i].seen_aim = seen[i].aim;
        }
        if (!seen[i].tracked)
        {
            seen[i].grip = m_hands[i].seen_grip;
            seen[i].aim = m_hands[i].seen_aim;
        }
        if (seen[i].busy)
        {
            seen[i].squeeze = seen[i].trigger = 0.0f;
            seen[i].stick.setZero();
        }
    }
    const Eigen::Vector3d step_of_head =
        m_head ? Eigen::Vector3d(head.translation() - *m_head) : Eigen::Vector3d(Eigen::Vector3d::Zero());
    m_head = head.translation();
    std::array<HandState, 2> calm = seen;
    std::array<double, 2> pulls{};
    for (size_t i = 0; i < 2; ++i)
    {
        if (m_hands[i].phase == Phase::Holding)
        {
            calm[i] = smoothed(dt, m_hands[i], seen[i]);
        }
        else
        {
            m_hands[i].motion = {};
        }
        // (relative to the head: who walks while holding on does not pull)
        pulls[i] = (step_of_head + m_hands[i].seen_grip.translation() - seen[i].grip.translation())
                       .dot(-calm[i].aim.linear().col(2));
    }
    hold_scene(dt, calm, pulls, probe);
    glide(dt, before, probe, feedback);
    for (int i = 0; i < 2; ++i)
    {
        Hand& hand = m_hands[size_t(i)];
        const HandState& state = seen[size_t(i)];
        if (hand.phase == Phase::Holding && hand.part)
        {
            hold_part(hand, calm[size_t(i)], before);
        }
        if (hand.phase == Phase::Armed && state.tracked)
        {
            const Eigen::Vector3d ahead = -state.aim.linear().col(2), ahead_before = -hand.seen_aim.linear().col(2);
            const Eigen::Vector3d up = (Eigen::Vector3d::UnitY() - ahead * ahead.y());
            const double blend = 1.0 - std::exp(-dt / 0.02);
            const double turning = up.norm() > 0.1 ? (ahead - ahead_before).dot(up.normalized()) / dt : 0.0;
            const double pulling = (hand.seen_grip.translation() - state.grip.translation()).dot(ahead) / dt;
            hand.flick += blend * (turning - hand.flick);
            hand.pull += blend * (pulling - hand.pull);
            if (hand.flick > flick_speed || hand.pull > pull_speed)
            {
                remember();
                hand.may_click = false;
                hand.phase = Phase::Flying;
                hand.from = drawn(hand);
                hand.time = 0.0;
                hand.duration = std::clamp(0.25 + 0.12 * (hand.from - palm(state)).norm(), 0.3, 0.7);
                feedback.pulse[size_t(i)] = 0.4f;
            }
        }
        if (hand.phase == Phase::Flying)
        {
            fetch(i, dt, state, feedback);
        }
        hand.pressed_for += dt;
        const bool moved =
            hand.phase == Phase::Holding && (state.grip.translation() - hand.pressed_at).norm() > click_movement;
        hand.may_click = hand.may_click && hand.pressed_for < click_seconds && !moved;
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
            release(i, state, calm[size_t(i)], probe, feedback);
        }
        if (was_triggered && !triggered && hand.may_click)
        {
            hand.may_click = false;
            feedback.click = Click{hand.pressed_on};
        }
        if (hand.phase == Phase::Free && squeezed && !was_squeezed)
        {
            press_grip(i, state, head, probe, feedback);
        }
        else if (hand.phase == Phase::Free && triggered && !was_triggered)
        {
            press_trigger(i, state, probe, feedback);
        }
        const bool lifts = flies(size_t(i)) && state.up_down; // use_sticks()
        if (state.primary && !hand.primary && !lifts)
        {
            bring_back(head, probe);
            feedback.pulse[size_t(i)] = 0.5f;
        }
        if (state.secondary && !hand.secondary && !lifts)
        {
            feedback.pulse[size_t(i)] = undo(probe) ? 0.5f : 0.1f;
        }
        // A click of the stick ends when it is let go: until then the other stick can still turn something. (A hand
        // that only holds it pressed in may get out of sight.)
        const bool stick_in = state.stick_in && !flies(size_t(i));
        const double pushed = state.stick.cast<double>().norm();
        if (stick_in && !hand.stick_in)
        {
            hand.stick_rests = hand.may_stick_click = state.tracked && !state.busy && hand.axis == Hand::Axis::None;
        }
        hand.stick_rests = hand.stick_rests && (stick_in || pushed > stick_rest);
        hand.may_stick_click = hand.may_stick_click && state.tracked && !state.busy && pushed <= stick_in_rest;
        if (hand.stick_in && !stick_in && std::exchange(hand.may_stick_click, false))
        {
            feedback.stick_click = true;
            feedback.pulse[size_t(i)] = 0.4f;
        }
        hand.stick_in = stick_in;
        hand.primary = state.primary;
        hand.secondary = state.secondary;
        hand.tracked = state.tracked;
        hand.seen_grip = state.grip;
        hand.seen_aim = state.aim;
        hand.grip = calm[size_t(i)].grip;
        hand.aim = calm[size_t(i)].aim;
    }
    use_sticks(dt, calm, head, probe, feedback);
    const bool moving =
        holds_scene(0) || holds_scene(1) || m_since_stick == 0.0 || (m_gliding && !m_gliding->hand.part);
    if (std::exchange(m_moving, moving) && !moving && settings.grow_inside && !m_trip)
    {
        grow_around(head.translation(), probe);
    }
    move_travellers(dt);
    if (settings.keep_level && !m_level)
    {
        const Eigen::Vector3d up = m_facing * straightened().second;
        m_facing = (Eigen::Quaterniond::FromTwoVectors(up, Eigen::Vector3d::UnitY()) * m_facing).normalized();
    }
    m_level = settings.keep_level;
    if (m_level && !m_trip && probe.radius > 0.0)
    {
        level_out(dt, head, probe);
    }

    for (int i = 0; i < 2; ++i)
    {
        look(i, seen[size_t(i)], probe, feedback);
    }
    return feedback;
}

} // namespace mesh_tools::viewer::headset

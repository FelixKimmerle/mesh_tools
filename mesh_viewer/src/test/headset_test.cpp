#include "headset_test.hpp"

#include "check.hpp"
#include "immersive/headset/headset_settings.hpp"
#include "immersive/headset/placement.hpp"
#include "immersive/headset/scene_hands.hpp"
#include "immersive/headset/scene_probe.hpp"
#include "render/camera.hpp"
#include "render/mesh_geometry.hpp"
#include "render/viewport_renderer.hpp"

#include "core/generators/surface_generators.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <iostream>
#include <numbers>
#include <optional>
#include <random>

namespace proc = mesh_tools::proc;
using namespace mesh_tools::viewer;
using namespace mesh_tools::viewer::headset;
using Eigen::Isometry3d;
using Eigen::Quaterniond;
using Eigen::Vector3d;

namespace
{

std::mt19937 g_random(2); // the same numbers in every run

double uniform(double lo, double hi)
{
    return std::uniform_real_distribution<double>(lo, hi)(g_random);
}
Vector3d random_vector(double size)
{
    return {uniform(-size, size), uniform(-size, size), uniform(-size, size)};
}
Quaterniond random_turn(double angle)
{
    return Quaterniond(Eigen::AngleAxisd(uniform(-angle, angle), random_vector(1.0).normalized()));
}
Isometry3d pose(const Vector3d& at, const Quaterniond& turn = Quaterniond::Identity())
{
    Isometry3d p = Isometry3d::Identity();
    p.linear() = turn.toRotationMatrix();
    p.translation() = at;
    return p;
}

Placement random_placement()
{
    Placement p;
    p.rotation = random_turn(3.0);
    p.position = random_vector(2.0);
    p.scale = std::exp(uniform(-4.0, 4.0));
    return p;
}

void test_placement()
{
    std::cout << "headset: the scene in the room\n";
    double inverse = 0.0, moved = 0.0, model = 0.0, image = 0.0;
    bool stereo = true;
    for (int i = 0; i < 200; ++i)
    {
        Placement p = random_placement();
        const Vector3d in_room = random_vector(3.0);
        inverse = std::max(inverse, (p.to_room(p.to_scene(in_room)) - in_room).norm());

        const Isometry3d hand = pose(random_vector(2.0), random_turn(3.0));
        const Vector3d local = random_vector(0.1);
        const Vector3d by_model = (p.model_of(hand) * local.cast<float>().homogeneous()).head<3>().cast<double>();
        model = std::max(model, (p.to_room(by_model) - hand * local).norm());

        // an eye sees a point of the scene where it is in the room
        EyeView eye{.pose = pose(random_vector(1.0), random_turn(3.0)),
                    .center = {float(uniform(-0.2, 0.2)), float(uniform(-0.2, 0.2))},
                    .half = {float(uniform(0.8, 1.2)), float(uniform(0.8, 1.2))}};
        const Vector3d seen(uniform(-0.5, 0.5), uniform(-0.5, 0.5), -uniform(0.5, 3.0));
        const Frustum f = eye_frustum(eye, p, ClipRange{});
        const Eigen::Vector4f clip =
            f.projection_matrix() * f.view_matrix() * p.to_scene(eye.pose * seen).cast<float>().homogeneous();
        const Eigen::Vector2f expected((float(seen.x() / -seen.z()) - eye.center.x()) / eye.half.x(),
                                       -(float(seen.y() / -seen.z()) - eye.center.y()) / eye.half.y());
        image = std::max(image, double((clip.head<2>() / clip.w() - expected).norm()));
        stereo = stereo && clip.z() > 0.0f && clip.z() < clip.w();

        const Vector3d from = random_vector(1.0), to = random_vector(1.0);
        const Vector3d in_scene = p.to_scene(from);
        p.move(from, to, random_turn(1.0), uniform(0.5, 2.0));
        moved = std::max(moved, (p.to_room(in_scene) - to).norm());
    }
    check(inverse < 1e-9 && moved < 1e-9, std::format("to the room and back: {} {}", inverse, moved));
    check(model < 1e-3, std::format("things in the room are drawn in the scene: {}", model));
    check(image < 1e-3 && stereo, std::format("an eye's picture: {}", image));

    // Whatever the camera shows as up (roughly) stands upright, and nothing is mirrored.
    bool upright = true;
    for (const ViewPreset preset : {ViewPreset::Isometric, ViewPreset::PosX, ViewPreset::NegY, ViewPreset::PosZ})
    {
        Camera camera;
        camera.set_view(preset, /*animate=*/false);
        const Quaterniond q = upright_as_seen(camera.orientation);
        const Vector3d up = q.conjugate() * Vector3d::UnitY();
        const Vector3d right = q * camera.right().cast<double>();
        upright = upright && std::abs(up.cwiseAbs().maxCoeff() - 1.0) < 1e-6 &&
                  up.dot(camera.up().cast<double>()) > 0.5 && right.x() > 0.99;
        if (preset == ViewPreset::Isometric)
        {
            upright = upright && up.z() > 0.99;
        }
    }
    check(upright, "the scene stands as the screen shows it");
}

// A scene of two spheres (parts 1 and 2), and somebody with two hands.
struct Rig
{
    struct Part
    {
        ObjectId id;
        Vector3d center;
        double radius;
    };
    std::array<Part, 2> parts{{{1, {10.0, 0.0, 0.0}, 3.0}, {2, {-4.0, 0.0, 0.0}, 5.0}}};
    SceneHands hands;
    std::array<HandState, 2> state;
    Isometry3d head = pose({0.0, 1.7, 0.0});
    SceneHands::Feedback feedback;
    static constexpr double dt = 1.0 / 90.0;

    Rig()
    {
        state[0].tracked = state[1].tracked = true;
        put(0, {-0.3, 1.2, -0.1});
        put(1, {0.3, 1.2, -0.1});
        hands.place(head, Quaterniond::Identity(), probe());
        step();
    }
    void put(int i, const Vector3d& at, const Quaterniond& turn = Quaterniond::Identity())
    {
        state[size_t(i)].grip = state[size_t(i)].aim = pose(at, turn);
    }
    SceneProbe probe() const
    {
        SceneProbe p;
        p.center = {2.0, 0.0, 0.0};
        p.radius = 11.0;
        const auto part_at = [this](const Part& part) {
            const auto it = hands.parts().find(part.id);
            return it == hands.parts().end() ? part.center : Vector3d(it->second * part.center);
        };
        p.ray = [this, part_at](const Vector3d& o, const Vector3d& d) -> std::optional<PartHit> {
            std::optional<PartHit> best;
            double nearest = 1e30;
            for (const Part& part : parts)
            {
                const Vector3d m = o - part_at(part);
                const double b = m.dot(d), c = m.squaredNorm() - part.radius * part.radius, disc = b * b - c;
                const double t = disc < 0.0 ? -1.0 : -b - std::sqrt(disc);
                if (t > 0.0 && t < nearest)
                {
                    nearest = t;
                    best = PartHit{part.id, o + t * d};
                }
            }
            return best;
        };
        p.touch = [this, part_at](const Vector3d& at, double reach) -> std::optional<PartHit> {
            for (const Part& part : parts)
            {
                const Vector3d m = at - part_at(part);
                if (std::abs(m.norm() - part.radius) < reach)
                {
                    return PartHit{part.id, part_at(part) + part.radius * m.normalized()};
                }
            }
            return std::nullopt;
        };
        p.part_sphere = [this](ObjectId id) {
            const Part& part = parts[id == 1 ? 0 : 1];
            return std::pair{part.center, part.radius};
        };
        return p;
    }
    void step(int frames = 1)
    {
        for (int i = 0; i < frames; ++i)
        {
            feedback = hands.update(dt, head, state, probe());
        }
    }
    // Moves a hand there within `seconds`.
    void move(int i, const Isometry3d& to, double seconds)
    {
        const Isometry3d from = state[size_t(i)].grip;
        const int frames = std::max(1, int(std::lround(seconds / dt)));
        for (int f = 1; f <= frames; ++f)
        {
            const double t = double(f) / frames;
            put(i, from.translation() + t * (to.translation() - from.translation()),
                Quaterniond(from.linear()).slerp(t, Quaterniond(to.linear())));
            step();
        }
    }
    void squeeze(int i, bool on)
    {
        state[size_t(i)].squeeze = on ? 1.0f : 0.0f;
        step();
    }
    void trigger(int i, bool on)
    {
        state[size_t(i)].trigger = on ? 1.0f : 0.0f;
        step();
    }
    Vector3d in_room(const Vector3d& scene) const
    {
        return hands.placement().to_room(scene);
    }
    Vector3d part_in_room(ObjectId id) const
    {
        const Part& part = parts[id == 1 ? 0 : 1];
        const auto it = hands.parts().find(id);
        return in_room(it == hands.parts().end() ? part.center : Vector3d(it->second * part.center));
    }
};

void test_whole_scene()
{
    std::cout << "headset: moving the scene with the hands\n";
    using Activity = SceneHands::Activity;
    {
        Rig r;
        const Vector3d middle = r.in_room({2.0, 0.0, 0.0});
        const double radius = 11.0 * r.hands.placement().scale;
        check(std::abs(radius - 0.35) < 1e-6 && middle.z() < -0.7 && middle.z() > -1.0 && middle.y() > 1.0 &&
                  middle.y() < 1.6 && r.hands.untouched(),
              "the scene appears in front of the viewer, below the eyes");

        // One hand: as if it were stuck to it.
        r.put(1, middle + Vector3d(0.1, 0.0, 0.3));
        r.step();
        check(r.hands.looks()[1].activity == Activity::InReach, "the hand is in reach");
        r.squeeze(1, true);
        check(r.hands.looks()[1].activity == Activity::Holding && r.feedback.pulse[1] > 0.0f, "it holds the scene");
        const Vector3d in_hand = r.state[1].grip.inverse() * r.in_room({5.0, 1.0, -2.0});
        r.move(1, pose({0.6, 0.9, -0.2}, random_turn(2.0)), 0.4);
        check((r.state[1].grip * in_hand - r.in_room({5.0, 1.0, -2.0})).norm() < 1e-9 && !r.hands.untouched(),
              "the scene follows the hand, turns included");
        r.squeeze(1, false);
        const Vector3d before = r.in_room({0.0, 0.0, 0.0});
        r.move(1, pose({0.0, 1.5, 0.3}), 0.2);
        check((r.in_room({0.0, 0.0, 0.0}) - before).norm() < 1e-12, "let go, it stays");
    }
    {
        // Both hands: the two points they hold stay in them, whatever they do.
        Rig r;
        r.put(0, {-0.25, 1.2, -0.7});
        r.put(1, {0.25, 1.2, -0.7});
        r.step();
        r.squeeze(0, true);
        r.squeeze(1, true);
        const Vector3d a = r.hands.placement().to_scene(r.state[0].grip.translation());
        const Vector3d b = r.hands.placement().to_scene(r.state[1].grip.translation());
        const double scale = r.hands.placement().scale;
        r.move(0, pose({-0.4, 1.4, -0.6}, random_turn(0.5)), 0.3);
        r.move(1, pose({0.5, 1.0, -0.3}, random_turn(0.5)), 0.3);
        const double off = std::max((r.in_room(a) - r.state[0].grip.translation()).norm(),
                                    (r.in_room(b) - r.state[1].grip.translation()).norm());
        check(off < 1e-6, std::format("two hands keep the points they hold: {}", off));
        check(r.hands.placement().scale > 1.5 * scale, "pulling them apart enlarges it");
    }
    {
        // A scene as large as a building stays level, and there is a limit.
        Rig r;
        for (int i = 0; i < 40; ++i)
        {
            r.put(0, {-0.1, 1.2, -0.7});
            r.put(1, {0.1, 1.2, -0.7});
            r.squeeze(0, true);
            r.squeeze(1, true);
            r.move(0, pose({-0.6, 1.3, -0.7}, random_turn(0.4)), 0.05);
            r.move(1, pose({0.6, 1.1, -0.6}, random_turn(0.4)), 0.05);
            r.squeeze(0, false);
            r.squeeze(1, false);
        }
        check(std::abs(11.0 * r.hands.placement().scale - 2000.0) < 1.0, "the scene grows up to 2 km");
        const double tilt = (r.hands.placement().rotation * Vector3d::UnitY() - Vector3d::UnitY()).norm();
        r.squeeze(1, true);
        r.move(1, pose({0.2, 1.4, -0.4}, random_turn(1.5)), 1.0);
        const double level = (r.hands.placement().rotation * Vector3d::UnitY() - Vector3d::UnitY()).norm();
        check(level < 0.02 * std::max(tilt, 0.05), std::format("a large scene levels out: {} from {}", level, tilt));
        r.squeeze(1, false);
        r.state[0].primary = true;
        r.step();
        check(std::abs(11.0 * r.hands.placement().scale - 0.35) < 1e-6 && r.hands.untouched(),
              "A / X puts it in front of the viewer again");
    }
    {
        // The stick turns the viewer: what was ahead is 30 degrees to the left after a turn to the right.
        Rig r;
        r.state[1].stick = {1.0f, 0.0f};
        r.step(30); // (held: once)
        const Vector3d middle = r.in_room({2.0, 0.0, 0.0}) - r.head.translation();
        const double angle = std::atan2(-middle.x(), -middle.z()) * 180.0 / std::numbers::pi;
        check(std::abs(angle - 30.0) < 1e-6, std::format("one step of the stick turns by 30 degrees: {}", angle));
        r.state[1].stick = {0.0f, 1.0f};
        const double scale = r.hands.placement().scale;
        r.step(90);
        check(std::abs(r.hands.placement().scale / scale - std::exp(1.2)) < 1e-2, "stick up enlarges it");
    }
    {
        // A controller that is out of sight for a while does not make it jump.
        Rig r;
        r.put(1, r.in_room({2.0, 0.0, 0.0}));
        r.step();
        r.squeeze(1, true);
        const Vector3d before = r.in_room({0.0, 0.0, 0.0});
        r.state[1].tracked = false;
        r.state[1].squeeze = 0.0f;
        r.step(10);
        r.state[1].tracked = true;
        r.state[1].squeeze = 1.0f;
        r.put(1, {1.0, 0.5, 0.5});
        r.step();
        check((r.in_room({0.0, 0.0, 0.0}) - before).norm() < 1e-12 && r.hands.looks()[1].activity == Activity::Holding,
              "a lost hand holds on, without a jump");
    }
}

void test_parts()
{
    std::cout << "headset: taking parts out, pulling them closer\n";
    using Activity = SceneHands::Activity;
    const auto at_part = [](const Rig& r, ObjectId id) -> Vector3d { // the palm on its surface
        const double radius = (id == 1 ? 3.0 : 5.0) * r.hands.placement().scale;
        return r.part_in_room(id) + Vector3d(0.0, 0.0, radius + 0.04);
    };
    {
        Rig r;
        const Vector3d other = r.part_in_room(2), home = r.part_in_room(1);
        r.put(1, at_part(r, 1));
        r.step();
        r.trigger(1, true);
        check(r.hands.parts().contains(1) && r.hands.looks()[1].activity == Activity::Holding,
              "the trigger takes the part there");
        r.move(1, pose(r.state[1].grip.translation() + Vector3d(0.3, 0.2, 0.3), random_turn(1.0)), 0.3);
        check((r.part_in_room(2) - other).norm() < 1e-12 && (r.part_in_room(1) - home).norm() > 0.3,
              "only that part moves");

        // from one hand to the other
        const Vector3d in_right = r.part_in_room(1);
        r.put(0, at_part(r, 1));
        r.step();
        r.trigger(0, true);
        check((r.part_in_room(1) - in_right).norm() < 1e-9, "handing it over does not move it");
        r.move(1, pose({0.8, 0.8, 0.4}), 0.2);
        check((r.part_in_room(1) - in_right).norm() < 1e-9, "the first hand has let go");
        r.move(0, pose({-0.5, 1.3, -0.4}), 0.2);
        check((r.part_in_room(1) - in_right).norm() > 0.1, "the second one has it");

        // The scene moves under it: a held part stays in the hand.
        const Vector3d held = r.part_in_room(1);
        r.put(1, r.in_room({2.0, 0.0, 0.0}));
        r.step();
        r.squeeze(1, true);
        r.move(1, pose(r.state[1].grip.translation() + Vector3d(0.0, -0.2, 0.1), random_turn(0.5)), 0.2);
        check((r.part_in_room(1) - held).norm() < 1e-9, "a held part does not move with the scene");
        r.squeeze(1, false);

        r.trigger(0, false);
        r.step(60);
        check(r.hands.parts().contains(1), "let go far away, it stays there");
        r.state[0].secondary = true;
        r.step(60);
        check(r.hands.parts().empty(), "B / Y puts it back");
    }
    {
        Rig r;
        r.put(1, at_part(r, 1));
        r.step();
        r.trigger(1, true);
        r.move(1, pose(r.state[1].grip.translation() + Vector3d(0.02, 0.02, 0.0)), 0.1);
        r.trigger(1, false);
        r.step(60);
        check(r.hands.parts().empty(), "let go near its place, it slips back");
    }
    for (const bool pull : {false, true})
    {
        // Far away: point, press, flick.
        Rig r;
        const Vector3d hand(0.4, 1.2, 0.8);
        const Vector3d target = r.part_in_room(1);
        const Quaterniond aim = Quaterniond::FromTwoVectors(-Vector3d::UnitZ(), target - hand);
        r.put(1, hand, aim);
        r.step(5);
        check(r.hands.looks()[1].activity == Activity::Pointing && r.hands.looks()[1].ray > 1.0,
              "a hand far away points at it");
        r.trigger(1, true);
        r.move(1, pose(hand + Vector3d(0.03, 0.0, 0.0), aim), 0.5);
        check(r.hands.looks()[1].activity == Activity::Armed && (r.part_in_room(1) - target).norm() < 1e-9,
              "pressing alone does not move it");
        if (pull)
        {
            r.move(1, pose(hand + Vector3d(0.0, 0.0, 0.2), aim), 0.15);
        }
        else
        {
            r.move(1, pose(hand, Quaterniond(Eigen::AngleAxisd(0.7, Vector3d::UnitX())) * aim), 0.12);
        }
        r.step(90);
        const double off = (r.part_in_room(1) - r.state[1].grip.translation()).norm();
        check(r.hands.looks()[1].activity == Activity::Holding && off < 0.25,
              std::format("{} brings it into the hand: {:.2f} m", pull ? "pulling" : "a flick", off));
        r.trigger(1, false);
    }
    {
        // The same with the whole scene; the button is released on the way.
        Rig r;
        const Vector3d hand(0.4, 1.2, 1.5);
        const Quaterniond aim = Quaterniond::FromTwoVectors(-Vector3d::UnitZ(), r.part_in_room(2) - hand);
        r.put(1, hand, aim);
        r.step(5);
        r.squeeze(1, true);
        r.move(1, pose(hand, Quaterniond(Eigen::AngleAxisd(0.7, Vector3d::UnitX())) * aim), 0.12);
        r.squeeze(1, false);
        r.step(90);
        check((r.part_in_room(2) - hand).norm() < 0.4 && r.hands.parts().empty() &&
                  r.hands.looks()[1].activity != Activity::Holding,
              "the whole scene comes, too");
        const Vector3d there = r.part_in_room(2);
        r.move(1, pose({0.0, 1.0, 0.5}), 0.2);
        check((r.part_in_room(2) - there).norm() < 1e-12, "and stays where it arrived");
    }
}

// What the hands find in real meshes: a ball at the origin and, twice as large, one at x = 5.
void test_probe()
{
    std::cout << "headset: what a hand touches\n";
    MeshGeometry geometry =
        build_mesh_geometry(proc::gen::icosphere(1.0, 4), proc::TopologyMode::Boundary, Vector3d::Zero());
    geometry.enable_bvh();
    const auto ball = std::make_shared<const MeshGeometry>(std::move(geometry));
    std::array<DrawItem, 2> items;
    items[0].faces = items[1].faces = ball;
    items[0].object = 7;
    items[1].object = 8;
    items[1].model.topLeftCorner<3, 3>() *= 2.0f;
    items[1].model(0, 3) = 5.0f;
    std::unordered_map<ObjectId, Isometry3d> parts;
    const SceneProbe probe = make_probe(items, parts, /*shrink=*/1.0f, Vector3d(3, 0, 0), 4.0);

    const auto part = [](const std::optional<PartHit>& hit) { return hit ? int(hit->part) : 0; };
    const Vector3d x = Vector3d::UnitX();
    auto hit = probe.ray(Vector3d(-4, 0, 0), x);
    check(part(hit) == 7 && (hit->point - Vector3d(-1, 0, 0)).norm() < 0.01, "a ray ends at the first surface");
    hit = probe.ray(Vector3d(2, 0, 0), x);
    check(part(hit) == 8 && (hit->point - Vector3d(3, 0, 0)).norm() < 0.02, "also on a scaled mesh");
    check(!probe.ray(Vector3d(-4, 3, 0), x), "a ray past everything finds nothing");

    check(part(probe.touch(Vector3d(0, 1.05, 0), 0.1)) == 7, "near a surface: touched");
    check(!probe.touch(Vector3d(0, 1.15, 0), 0.1), "a bit too far away");
    check(part(probe.touch(Vector3d(5, 2.05, 0), 0.1)) == 8, "the reach is in scene units, on a scaled mesh too");
    check(!probe.touch(Vector3d(5, 2.15, 0), 0.1), "a bit too far from the scaled mesh");
    check(part(probe.touch(Vector3d(0.1, 0.2, 0), 0.1)) == 7, "a hand inside a solid holds it");
    check(part(probe.touch(Vector3d(5.3, 0.4, 0.2), 0.1)) == 8, "inside the other one");
    check(!probe.touch(Vector3d(2, 0, 0), 0.1), "between them: nothing");

    parts[7] = pose(Vector3d(0, 10, 0), random_turn(3.0)); // taken away
    check(!probe.touch(Vector3d(0.1, 0.2, 0), 0.1), "a part taken away is not where it was");
    check(part(probe.touch(Vector3d(0, 11.05, 0), 0.1)) == 7, "but where it is drawn now");
    check(part(probe.ray(Vector3d(-4, 0, 0), x)) == 8, "and no longer in the way");
    const std::array<uint8_t, 1> hidden = {0};
    items[1].visible_blocks = hidden;
    check(!probe.ray(Vector3d(-4, 0, 0), x) && !probe.touch(Vector3d(5, 2.05, 0), 0.1), "hidden blocks are not there");
}

void test_settings()
{
    std::cout << "headset: settings\n";
    HeadsetSettings s;
    s.hands = {.size = 1.25f, .upright = SceneHands::Upright::Never, .turn_step = 45.0f};
    s.resolution = 0.8f;
    s.msaa_samples = 2;
    s.floor = false;
    s.monitor = MonitorView::Scene;
    s.steady = false;
    s.field_of_view = 80.0f;
    s.monitor_interval = 3;
    check(headset_settings_from_text(to_text(s)) == s, "settings survive the file");
    check(headset_settings_from_text("size=99\nmonitor=17\nnonsense=1\nresolution=nan\n").hands.size == 5.0f,
          "values out of range are limited");
    check(headset_settings_from_text("") == HeadsetSettings{}, "no file: the defaults");
}

} // namespace

void test_headset()
{
    test_placement();
    test_whole_scene();
    test_parts();
    test_probe();
    test_settings();
}

#include "headset_test.hpp"

#include "check.hpp"
#include "immersive/headset/headset_settings.hpp"
#include "immersive/headset/placement.hpp"
#include "immersive/headset/room_panel.hpp"
#include "immersive/headset/scene_hands.hpp"
#include "immersive/headset/scene_probe.hpp"
#include "labels/spatial_labels.hpp"
#include "render/camera.hpp"
#include "render/mesh_geometry.hpp"
#include "render/render_settings.hpp"
#include "render/viewport_renderer.hpp"

#include "core/generators/surface_generators.hpp"
#include "core/topology/mesh_topology.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <iostream>
#include <memory>
#include <numbers>
#include <optional>
#include <random>
#include <set>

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

// A surface over a square of 120 x 120 in the plane across `up` (an axis), and how high it is there.
struct Country
{
    std::array<DrawItem, 1> items;
    std::unordered_map<ObjectId, Isometry3d> parts;

    template <typename Height> Country(int up, Height&& height)
    {
        constexpr int64_t n = 48;
        proc::Mesh64 mesh;
        mesh.cell_blocks.push_back({"triangles", mesh_tools::ElementType(0, 2), {}, {}});
        for (int64_t i = 0; i <= n; ++i)
        {
            for (int64_t j = 0; j <= n; ++j)
            {
                const double x = 120.0 * (double(i) / n - 0.5), y = 120.0 * (double(j) / n - 0.5);
                Vector3d p;
                p[(up + 1) % 3] = x;
                p[(up + 2) % 3] = y;
                p[up] = height(x, y);
                mesh.points.insert(mesh.points.end(), {p.x(), p.y(), p.z()});
                if (i < n && j < n)
                {
                    const int64_t a = i * (n + 1) + j, b = a + n + 1;
                    auto& corners = mesh.cell_blocks[0].connectivity;
                    corners.insert(corners.end(), {a, b, b + 1, a, b + 1, a + 1});
                }
            }
        }
        auto faces =
            std::make_shared<MeshGeometry>(build_mesh_geometry(mesh, proc::TopologyMode::Boundary, Vector3d::Zero()));
        faces->enable_bvh();
        items[0].faces = std::move(faces);
        items[0].object = 1;
    }
    SceneProbe probe() const
    {
        return make_probe(items, parts, 1.0f, Vector3d::Zero(), 86.0);
    }
};
double hills(double x, double y)
{
    return 3.0 * std::sin(x / 9.0) * std::cos(y / 7.0);
}

// A scene of two spheres (parts 1 and 2), or a landscape, and somebody with two hands.
struct Rig
{
    struct Part
    {
        ObjectId id;
        Vector3d center;
        double radius;
    };
    std::array<Part, 2> parts{{{1, {10.0, 0.0, 0.0}, 3.0}, {2, {-4.0, 0.0, 0.0}, 5.0}}};
    Vector3d center{2.0, 0.0, 0.0}; // of the scene, and its size
    double radius = 11.0;
    SceneHands hands;
    std::array<HandState, 2> state;
    Isometry3d head = pose({0.0, 1.7, 0.0});
    SceneHands::Feedback feedback;
    static constexpr double dt = 1.0 / 90.0;
    const Country* country = nullptr;

    explicit Rig(const Country* landscape = nullptr) : country(landscape)
    {
        if (country)
        {
            center = Vector3d::Zero();
            radius = country->probe().radius;
        }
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
        if (country)
        {
            return country->probe();
        }
        SceneProbe p;
        p.center = center;
        p.radius = radius;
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
    void stick(int i, float x, float y, int frames)
    {
        state[size_t(i)].stick = {x, y};
        step(frames);
        state[size_t(i)].stick = {0.0f, 0.0f};
        step();
    }
    void aim_at(int i, const Vector3d& from, const Vector3d& to)
    {
        put(i, from, Quaterniond::FromTwoVectors(-Vector3d::UnitZ(), to - from));
        step(3);
    }
    void primary(int i) // and the short animation that follows
    {
        state[size_t(i)].primary = true;
        step(40);
        state[size_t(i)].primary = false;
        step();
    }
    void secondary(int i)
    {
        state[size_t(i)].secondary = true;
        step(40);
        state[size_t(i)].secondary = false;
        step();
    }
    double difference(const Placement& other) const // m, of points of the scene
    {
        double d = 0.0;
        for (const Vector3d& p : {Vector3d(center), Vector3d(center + radius * Vector3d::UnitX()),
                                  Vector3d(center + radius * Vector3d::UnitY())})
        {
            d = std::max(d, (other.to_room(p) - in_room(p)).norm());
        }
        return d;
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
        r.squeeze(1, true);
        check(r.hands.looks()[1].activity == Activity::Holding && r.hands.looks()[1].scene &&
                  r.feedback.pulse[1] > 0.0f,
              "it holds the scene");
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
        check(r.hands.placement().scale > 1.5 * scale && r.hands.zoom() && r.hands.zoom()->hands[0],
              "pulling them apart enlarges it");
    }
    {
        // A scene as large as a building can be kept level, and there is a limit.
        Rig r;
        r.hands.settings.keep_level = true;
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
        r.primary(0);
        check(std::abs(11.0 * r.hands.placement().scale - 0.35) < 1e-6 && r.hands.untouched(),
              "A / X puts it in front of the viewer again");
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
    {
        // The hand is with something else: a menu.
        Rig r;
        const Placement before = r.hands.placement();
        r.put(1, r.in_room({2.0, 0.0, 0.0}));
        r.state[1].busy = true;
        r.state[1].stick = {1.0f, 1.0f};
        r.squeeze(1, true);
        r.trigger(1, true);
        r.move(1, pose({0.5, 1.0, 0.0}), 0.2);
        check(r.difference(before) < 1e-12 && r.hands.parts().empty() && !r.hands.occupied(1) &&
                  r.hands.looks()[1].activity == Activity::Idle,
              "a busy hand does nothing in the scene");
    }
}

void test_from_afar()
{
    std::cout << "headset: holding the scene from afar\n";
    {
        Rig r;
        const Vector3d hand(0.4, 1.2, 0.8);
        const Vector3d target = r.part_in_room(2);
        r.aim_at(1, hand, target);
        const Quaterniond aim(r.state[1].aim.linear());
        const Vector3d back = r.state[1].aim.linear().col(2), across = r.state[1].aim.linear().col(0);
        r.squeeze(1, true);
        check(r.hands.looks()[1].activity == SceneHands::Activity::Holding && r.hands.looks()[1].target,
              "it is held at once, without a flick");
        const double distance = (target - hand).norm();
        r.move(1, pose(hand + 0.1 * across, aim), 0.3);
        r.step(60);
        check((r.part_in_room(2) - target - 0.1 * across).norm() < 0.01, "to the side it moves like the hand");
        r.move(1, pose(hand + 0.2 * back, aim), 0.3);
        r.step(60);
        const double now = (r.part_in_room(2) - r.state[1].grip.translation()).norm();
        check(now < 0.7 * distance && now > 0.3, std::format("pulling brings it closer: {} from {} m", now, distance));

        // Who walks while they hold it does not pull.
        const Vector3d in_hand = r.part_in_room(2) - r.state[1].grip.translation();
        for (int i = 0; i < 90; ++i)
        {
            r.head.translation() += Vector3d(0.0, 0.0, 0.01);
            r.put(1, r.state[1].grip.translation() + Vector3d(0.0, 0.0, 0.01), aim);
            r.step();
        }
        r.step(60);
        check((r.part_in_room(2) - r.state[1].grip.translation() - in_hand).norm() < 0.02, "walking does not pull");
        r.squeeze(1, false);
        r.secondary(1);
        check((r.part_in_room(2) - target).norm() < 1e-9 && r.hands.untouched(), "B / Y takes it back");
    }
    {
        // A landscape in life size.
        const Country country(1, hills);
        Rig r(&country);
        r.hands.settings.keep_level = true;
        r.hands.true_size(1.0, r.head, r.probe());
        r.step(40);
        const auto under = [&](const Isometry3d& from) { // that ray, or below the head
            const Placement& place = r.hands.placement();
            const Vector3d way = &from == &r.head ? Vector3d(-Vector3d::UnitY()) : Vector3d(-from.linear().col(2));
            return r.probe().ray(place.to_scene(from.translation()), place.rotation.conjugate() * way);
        };
        const auto feet = under(r.head);
        check(std::abs(r.hands.placement().scale - 1.0) < 1e-9 && feet && std::abs(r.in_room(feet->point).y()) < 1e-3 &&
                  !r.hands.is_object(r.head, r.probe()),
              "in life size, the viewer stands on it");
        const auto down = [](double degrees) {
            return Quaterniond(Eigen::AngleAxisd(-degrees * std::numbers::pi / 180.0, Vector3d::UnitX()));
        };
        const Vector3d hand(0.3, 1.2, -0.1);
        r.put(1, hand, down(45.0));
        r.step(3);
        const Vector3d held = under(r.state[1].aim)->point;
        r.squeeze(1, true);
        r.move(1, pose(hand, down(30.0)), 0.3);
        const auto off_the_ray = [&] {
            const Vector3d there = r.in_room(held) - r.state[1].aim.translation();
            return there.cross(r.state[1].aim.linear().col(2)).norm();
        };
        check(off_the_ray() < 0.01 && std::abs(r.in_room(held).z()) > 1.5,
              std::format("the ground is dragged by the point under the ray: {} m off", off_the_ray()));

        // It cannot roll with the hand: twisting that turns it, a little does not.
        const auto level = [&] { return (r.hands.placement().rotation * Vector3d::UnitY()).y() > 1.0 - 1e-9; };
        const auto heading_of = [&] {
            const Vector3d x = r.hands.placement().rotation * Vector3d::UnitX();
            return std::atan2(-x.z(), x.x()) * 180.0 / std::numbers::pi; // counterclockwise from above
        };
        const auto rolled = [](double degrees) { // clockwise for who holds it
            return Quaterniond(Eigen::AngleAxisd(-degrees * std::numbers::pi / 180.0, Vector3d::UnitZ()));
        };
        const Vector3d place = r.in_room(held);
        const double before = heading_of();
        r.move(1, pose(hand, down(30.0) * rolled(8.0)), 0.2);
        check(level() && std::abs(heading_of() - before) < 1e-6, "a small twist of the wrist does nothing");
        r.move(1, pose(hand, down(30.0) * rolled(60.0)), 0.4);
        check(level() && std::abs(heading_of() - before + 50.0) < 0.5 && (r.in_room(held) - place).norm() < 0.02,
              std::format("a larger one turns the landscape like a knob: {:.1f} degrees", heading_of() - before));
        r.squeeze(1, false);
    }
}

// Every scene turns with the hands, whatever it is; if it is to stay level, somebody says so.
void test_level()
{
    std::cout << "headset: keeping the scene level\n";
    const auto about_x = [](double degrees) {
        return Quaterniond(Eigen::AngleAxisd(degrees * std::numbers::pi / 180.0, Vector3d::UnitX()));
    };
    const Quaterniond roll(Eigen::AngleAxisd(1.0, Vector3d::UnitZ()));
    const Vector3d hand(0.3, 1.2, -0.3);
    const auto turn_with = [&](Rig& r, const Quaterniond& turn) {
        r.put(1, hand);
        r.step();
        r.squeeze(1, true);
        r.move(1, pose(hand, turn), 0.3);
        r.squeeze(1, false);
    };
    const auto up_in_room = [](const Rig& r, const Vector3d& axis) {
        return (r.hands.placement().rotation * axis).dot(Vector3d::UnitY());
    };
    const Country country(2, hills);
    for (const bool large : {false, true})
    {
        for (const Country* scene : {static_cast<const Country*>(nullptr), &country})
        {
            const std::string name = std::format("{} {}", large ? "large" : "small", scene ? "hills" : "balls");
            Rig r(scene);
            check(r.hands.placement().rotation.angularDistance(Quaterniond::Identity()) < 1e-9,
                  name + ": they appear as they are seen on the monitor");
            if (large)
            {
                r.hands.true_size(2.0, r.head, r.probe());
                r.step(40);
                check(!r.hands.is_object(r.head, r.probe()), name + ": somebody stands in them");
            }
            const Quaterniond before = r.hands.placement().rotation;
            const Vector3d in_hand = r.hands.placement().to_scene(hand);
            turn_with(r, roll);
            const auto off = [&] { return r.hands.placement().rotation.angularDistance(roll * before); };
            check(off() < 1e-6 && (r.in_room(in_hand) - hand).norm() < 1e-6,
                  std::format("{}: twisting the wrist rolls them, {} rad off", name, off()));
            r.stick(1, 0.0f, 0.5f, 20);
            r.step(90);
            check(off() < 1e-6, name + ": let go and enlarged, they stay tilted");
        }
    }
    {
        // A map that hangs in front of the viewer, laid down by hand, not quite flat. Its north is away from them.
        Rig r(&country);
        turn_with(r, about_x(-75.0));
        const Vector3d middle = r.in_room(r.center);
        check(up_in_room(r, Vector3d::UnitZ()) < 0.98, "it is tilted a bit");
        r.hands.settings.keep_level = true;
        r.step(180);
        check(up_in_room(r, Vector3d::UnitZ()) > 1.0 - 1e-9 && (r.in_room(r.center) - middle).norm() < 1e-9,
              "kept level: it is straightened as it lies");
        turn_with(r, roll * about_x(30.0));
        check(up_in_room(r, Vector3d::UnitZ()) > 1.0 - 1e-9, "the hands do not tilt it any more");
        r.primary(1);
        check(up_in_room(r, Vector3d::UnitZ()) > 1.0 - 1e-9 && r.hands.untouched(), "A puts it there lying");
        r.secondary(1);
        r.secondary(1);
        r.step(180);
        check(up_in_room(r, Vector3d::UnitZ()) > 1.0 - 1e-9, "undo does not tilt it either");
        r.hands.settings.keep_level = false;
        turn_with(r, roll);
        check(up_in_room(r, Vector3d::UnitZ()) < 0.9, "switched off, it can be tilted again");
    }
    {
        // Life size: an object stays as it is held, somebody who is to stand on something gets it upright.
        Rig r(&country);
        turn_with(r, about_x(-75.0));
        const Quaterniond turned = r.hands.placement().rotation;
        r.hands.true_size(0.01, r.head, r.probe());
        r.step(40);
        check(r.hands.placement().rotation.angularDistance(turned) < 1e-9,
              "a model in life size stays as it is turned");
        r.hands.true_size(1.0, r.head, r.probe());
        r.step(40);
        const Placement& place = r.hands.placement();
        const auto feet = r.probe().ray(place.to_scene(r.head.translation()), -Vector3d::UnitZ());
        check(up_in_room(r, Vector3d::UnitZ()) > 1.0 - 1e-9 && feet && std::abs(r.in_room(feet->point).y()) < 1e-3,
              "a country is upright, and the viewer stands on it");
    }
}

void test_sticks()
{
    std::cout << "headset: sticks\n";
    const double degree = std::numbers::pi / 180.0;
    const auto turned = [&](const Placement& from, const Placement& to) {
        const Eigen::AngleAxisd turn(to.rotation * from.rotation.conjugate());
        return turn.angle() * turn.axis().y() / degree;
    };
    {
        Rig r;
        const Placement before = r.hands.placement();
        const Vector3d middle = r.in_room(r.center);
        r.stick(1, 1.0f, 0.0f, 45);
        const double angle = turned(before, r.hands.placement());
        check((r.in_room(r.center) - middle).norm() < 1e-9 && angle > 30.0 && angle < 90.0 && r.hands.motion() == 0.0,
              std::format("an object turns in place: {} degrees", angle));

        // Enlarged around the place pointed at.
        r.aim_at(1, {0.4, 1.2, 0.5}, r.part_in_room(2));
        const auto hit = r.hands.looks()[1].hit;
        check(hit && hit->part == 2, "it points at the part");
        const Vector3d there = r.in_room(hit->point);
        const double scale = r.hands.placement().scale;
        r.state[1].stick = {0.0f, 1.0f};
        r.step(45);
        check(r.hands.zoom() && (r.hands.zoom()->pivot - there).norm() < 1e-6, "the center of the zoom is known");
        r.stick(1, 0.0f, 0.0f, 1);
        check(r.hands.placement().scale > 1.5 * scale && (r.in_room(hit->point) - there).norm() < 1e-6,
              "stick up enlarges it around the place pointed at");
        r.stick(1, 0.0f, -1.0f, 45);
        check(std::abs(r.hands.placement().scale / scale - 1.0) < 0.05, "and down makes it smaller again");
    }
    {
        // Inside of a large scene, the viewer turns: what was ahead is 30 degrees to the left after a turn to the
        // right.
        Rig r;
        r.hands.true_size(2.0, r.head, r.probe());
        r.step(40);
        const Placement before = r.hands.placement();
        const Vector3d ahead = before.to_scene(r.head * Vector3d(0.0, 0.0, -1.0));
        r.stick(1, 1.0f, 0.0f, 30); // (held: once)
        const Vector3d now = r.hands.placement().to_room(ahead) - r.head.translation();
        const double angle = std::atan2(-now.x(), -now.z()) / degree;
        check(std::abs(angle - 30.0) < 1e-6 && std::abs(now.norm() - 1.0) < 1e-6,
              std::format("one step of the stick turns the viewer by 30 degrees: {}", angle));
        r.stick(1, -1.0f, 0.0f, 5);
        check(r.difference(before) < 1e-6, "and back");
    }
    {
        // Flying: along the ray, faster if there is far to go.
        double way[2];
        for (int i = 0; i < 2; ++i)
        {
            Rig r;
            r.head.translation().z() = i == 0 ? 0.0 : 8.0;
            const Vector3d target = r.part_in_room(2);
            const Vector3d hand = r.head.translation() + Vector3d(-0.2, -0.4, -0.2);
            r.aim_at(0, hand, target);
            r.stick(0, 0.0f, 1.0f, 45);
            const Vector3d moved = r.part_in_room(2) - target;
            way[i] = moved.norm();
            check(moved.normalized().dot((hand - target).normalized()) > 0.999, "one flies where the hand points");
        }
        check(way[0] > 0.1 && way[0] < 0.8 && way[1] > 4.0 * way[0],
              std::format("faster if it is further away: {:.2f} and {:.2f} m", way[0], way[1]));
        Rig r;
        r.hands.settings.swap_sticks = true;
        const Vector3d target = r.part_in_room(2);
        r.aim_at(1, {0.2, 1.3, -0.2}, target);
        r.stick(1, 0.0f, 1.0f, 30);
        check(r.hands.placement().scale * 11.0 < 0.351 && (r.part_in_room(2) - target).norm() > 0.05,
              "the sticks can be swapped");
    }
    {
        // Up and down, with the two buttons of the hand that flies.
        const Country country(1, hills);
        Rig r(&country);
        r.hands.true_size(1.0, r.head, r.probe());
        r.step(40);
        r.state[0].up_down = r.state[1].up_down = true;
        const Placement start = r.hands.placement();
        const auto risen = [&]() -> Vector3d { return start.to_room(r.center) - r.in_room(r.center); };
        r.state[0].secondary = true;
        r.step(90);
        const double first = risen().y();
        r.step(90);
        const double second = risen().y() - first;
        r.state[0].secondary = false;
        r.step();
        check(first > 0.4 && first < 2.0 && std::hypot(risen().x(), risen().z()) < 1e-9 && r.hands.motion() == 0.0,
              std::format("Y: straight up, {:.2f} m in the first second", first));
        check(second > 1.2 * first, std::format("faster with more room below: {:.2f} m", second));
        const double top = risen().y();
        r.state[0].primary = true;
        r.step(45);
        check(risen().y() < top - 0.5 && r.hands.motion() == 1.0, "X: down");
        r.state[0].primary = false;
        r.step();
        r.secondary(1);
        check(r.difference(start) < 1e-6, "B takes both back");
        r.primary(1);
        check(r.hands.untouched(), "A still puts the scene in front of the viewer");
        r.secondary(1);
        r.hands.settings.swap_sticks = true;
        r.state[1].secondary = true;
        r.step(30);
        r.state[1].secondary = false;
        r.step();
        check(risen().y() > 0.05, "the other hand flies: its buttons are up and down");
        r.secondary(0);
        check(r.difference(start) < 1e-6, "and undo is on the left then");
        r.state[1].secondary = r.state[1].busy = true;
        r.step(30);
        check(r.difference(start) < 1e-6, "not while it is with the menu");
    }
    {
        // While a hand holds the scene, its stick enlarges it around the hand.
        Rig r;
        r.put(1, r.in_room(r.center) + Vector3d(0.05, 0.0, 0.2));
        r.step();
        r.squeeze(1, true);
        const Vector3d in_hand = r.hands.placement().to_scene(r.state[1].grip.translation());
        const double scale = r.hands.placement().scale;
        r.stick(1, 0.0f, 1.0f, 45);
        check(r.hands.placement().scale > 1.5 * scale &&
                  (r.in_room(in_hand) - r.state[1].grip.translation()).norm() < 1e-6,
              "larger around the hand that holds it");
        const Placement before = r.hands.placement();
        r.stick(1, -1.0f, 0.0f, 30);
        check(turned(before, r.hands.placement()) < -15.0 &&
                  (r.in_room(in_hand) - r.state[1].grip.translation()).norm() < 1e-6,
              "turned around it");
        r.squeeze(1, false);
    }
}

void test_undo()
{
    std::cout << "headset: taking movements back\n";
    Rig r;
    const Placement start = r.hands.placement();
    check(!r.hands.can_undo(), "nothing to take back in the beginning");
    r.put(1, r.in_room(r.center));
    r.step();
    r.squeeze(1, true);
    r.move(1, pose({0.4, 1.0, -0.3}, random_turn(1.0)), 0.2);
    r.squeeze(1, false);
    const Placement moved = r.hands.placement();
    // two pushes shortly after one another are one step
    r.put(1, {0.4, 1.2, 0.6});
    r.step(90);
    r.stick(1, 0.0f, 1.0f, 20);
    r.stick(1, 0.0f, 1.0f, 20);
    const Placement enlarged = r.hands.placement();
    r.step(90);
    r.primary(1);
    check(r.difference(enlarged) > 0.05 && r.hands.untouched(), "in front of the viewer");
    r.secondary(1);
    check(r.difference(enlarged) < 1e-6, "back where it was enlarged");
    r.secondary(1);
    check(r.difference(moved) < 1e-6, "back to its size");
    r.secondary(0);
    check(r.difference(start) < 1e-6 && r.hands.untouched() && !r.hands.can_undo(), "back to the start");
    r.squeeze(1, true); // pressed without a movement
    r.squeeze(1, false);
    check(!r.hands.undo(r.probe()), "a press alone is not worth a step");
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
        check(r.hands.looks()[1].activity == Activity::InReach && r.hands.looks()[1].hit->part == 1,
              "the hand is at the part");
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
        check(r.hands.parts().contains(1) && !r.feedback.click, "let go far away, it stays there");
        const Vector3d there = r.part_in_room(1);
        r.hands.return_parts();
        r.step(60);
        check(r.hands.parts().empty(), "all parts back in their places");
        r.secondary(0);
        check((r.part_in_room(1) - there).norm() < 1e-9, "that can be taken back, too");
        for (int i = 0; i < 10 && r.hands.can_undo(); ++i)
        {
            r.secondary(0);
        }
        check(r.hands.parts().empty() && (r.part_in_room(1) - home).norm() < 1e-9 &&
                  (r.part_in_room(2) - other).norm() < 1e-9,
              "step by step everything goes back");
    }
    {
        Rig r;
        r.put(1, at_part(r, 1));
        r.step();
        r.trigger(1, true);
        r.move(1, pose(r.state[1].grip.translation() + Vector3d(0.025, 0.02, 0.0)), 0.1);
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
        r.aim_at(1, hand, target);
        const Quaterniond aim(r.state[1].aim.linear());
        check(r.hands.looks()[1].activity == Activity::Pointing && r.hands.looks()[1].hit->part == 1 &&
                  (*r.hands.looks()[1].target - hand).norm() > 1.0,
              "a hand far away points at it");
        r.trigger(1, true);
        r.move(1, pose(hand + Vector3d(0.03, 0.0, 0.0), aim), 0.6);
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
        check(r.hands.looks()[1].activity == Activity::Holding && !r.hands.looks()[1].scene && off < 0.25,
              std::format("{} brings it into the hand: {:.2f} m", pull ? "pulling" : "a flick", off));
        r.trigger(1, false);
        check(!r.feedback.click, "that was no click");
    }
}

void test_clicks()
{
    std::cout << "headset: clicks\n";
    Rig r;
    const Vector3d home = r.part_in_room(1), hand(0.4, 1.2, 0.8);
    const auto click = [&](int frames) {
        r.trigger(1, true);
        r.step(frames);
        r.trigger(1, false);
        return r.feedback.click;
    };
    r.aim_at(1, hand, home);
    auto clicked = click(10);
    check(clicked && clicked->hit && clicked->hit->part == 1 && r.hands.parts().empty(), "a click from afar");
    check(!click(60) && r.hands.parts().empty(), "pressed for longer it is none, and nothing has moved");
    r.aim_at(1, hand, home + Vector3d(0.0, 1.0, 0.0));
    clicked = click(10);
    check(clicked && !clicked->hit, "a click beside the scene");

    r.put(1, home + Vector3d(0.0, 0.0, 3.0 * r.hands.placement().scale + 0.04));
    r.step();
    clicked = click(10);
    check(clicked && clicked->hit && clicked->hit->part == 1 && r.hands.parts().empty(), "a click by touching it");

    // The slight movement of a click does not displace a part that was taken out before.
    r.trigger(1, true);
    r.move(1, pose(r.state[1].grip.translation() + Vector3d(0.3, 0.2, 0.2)), 0.3);
    r.trigger(1, false);
    r.step();
    const Vector3d there = r.part_in_room(1);
    r.trigger(1, true);
    r.move(1, pose(r.state[1].grip.translation() + Vector3d(0.004, 0.0, 0.0)), 0.1);
    r.trigger(1, false);
    check(r.feedback.click && (r.part_in_room(1) - there).norm() < 1e-9, "a click leaves everything where it is");
}

void test_panel()
{
    std::cout << "headset: the menu in the room\n";
    constexpr double dt = 1.0 / 90.0;
    RoomPanel panel(1.0);
    Isometry3d head = pose({0.3, 1.6, 0.2}, Quaterniond(Eigen::AngleAxisd(0.8, Vector3d::UnitY())));
    std::array<HandState, 2> hands;
    hands[1].tracked = true;
    std::array<bool, 2> occupied{};
    const auto step = [&](int frames = 1) {
        for (int i = 0; i < frames; ++i)
        {
            panel.update(dt, head, hands, occupied);
        }
    };
    // a hand at the hip that aims at a place on the panel (from its top left)
    const auto aim = [&](double x, double y) {
        const Vector3d hand = head.translation() + Vector3d(0.1, -0.4, 0.0);
        const Vector3d at = panel.pose() * Vector3d((x - 0.5) * panel.size().x(), (0.5 - y) * panel.size().y(), 0.0);
        hands[1].grip = hands[1].aim = pose(hand, Quaterniond::FromTwoVectors(-Vector3d::UnitZ(), at - hand));
    };
    step();
    check(!panel.open() && !panel.pointer() && !panel.has(1), "closed, it is not there");
    panel.show(head);
    const Vector3d to_head = head.translation() - panel.pose().translation();
    check(to_head.norm() > 0.5 && to_head.norm() < 0.9 &&
              to_head.normalized().dot(panel.pose().linear().col(2)) > 0.999 &&
              std::abs(panel.pose().linear().col(0).y()) < 1e-9 && panel.pose().linear().determinant() > 0.999,
          "it faces the viewer, upright");
    const auto off = [&](double x, double y) { return (panel.pointer()->at - Eigen::Vector2d(x, y)).norm(); };
    aim(0.25, 0.75);
    step(60);
    check(panel.pointer() && panel.pointer()->hand == 1 && off(0.25, 0.75) < 1e-3 && panel.has(1) && !panel.has(0) &&
              panel.target(1),
          "a ray is a mouse");

    // The finger that presses the trigger moves the hand: the pointer stays.
    hands[1].trigger = 0.3f;
    step(3);
    aim(0.26, 0.76);
    hands[1].trigger = 0.6f;
    step(20);
    check(panel.pointer()->pressed && off(0.25, 0.75) < 1e-3, "pressing does not move the pointer");
    aim(0.27, 0.9);
    hands[1].trigger = 0.0f;
    step();
    check(!panel.pointer()->pressed && off(0.25, 0.75) < 1e-3, "nor does letting go");
    step(60);
    check(off(0.27, 0.9) < 1e-3, "then it follows again");
    hands[1].trigger = 1.0f;
    step(3);
    aim(0.6, 0.9);
    step(60);
    check(panel.pointer()->pressed && off(0.6, 0.9) < 1e-3, "moved further, it drags");
    aim(1.4, 0.9);
    step(60);
    check(panel.pointer() && panel.pointer()->pressed, "beyond the edge, too");
    hands[1].trigger = 0.0f;
    step(2);
    check(!panel.pointer() && !panel.has(1), "until the button is released");

    // What was pressed elsewhere is not meant for it.
    hands[1].trigger = 1.0f;
    step(2);
    aim(0.5, 0.5);
    step(10);
    check(!panel.has(1), "a trigger pressed beside it does not press it");
    hands[1].trigger = 0.0f;
    step(10);
    occupied[1] = true;
    step();
    check(!panel.has(1), "nor a hand that holds something");
    occupied[1] = false;
    hands[1].stick = {0.0f, 1.0f};
    step(3);
    check(panel.pointer() && panel.pointer()->scroll > 1.0, "the stick scrolls");
    hands[1].stick = {0.0f, 0.0f};

    // Carried elsewhere, and back at the same place beside the viewer the next time.
    const Vector3d before = panel.pose().translation();
    hands[1].squeeze = 1.0f;
    step(2);
    for (int i = 0; i < 30; ++i)
    {
        hands[1].grip.translation() += Vector3d(0.01, 0.005, 0.0);
        hands[1].aim = hands[1].grip;
        step();
    }
    const Vector3d carried = panel.pose().translation();
    check((carried - before - Vector3d(0.3, 0.15, 0.0)).norm() < 1e-6 && panel.has(1) && !panel.pointer(),
          "the grip carries it");
    hands[1].squeeze = 0.0f;
    step();
    const Vector3d beside = heading(head).conjugate() * (carried - head.translation());
    panel.close();
    step();
    head = pose({-2.0, 1.4, 1.0}, Quaterniond(Eigen::AngleAxisd(-2.0, Vector3d::UnitY())));
    panel.show(head);
    check((heading(head).conjugate() * (panel.pose().translation() - head.translation()) - beside).norm() < 1e-6,
          "it comes back where it was put");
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
    // ... and says what is there: this triangle has the place on it
    const auto corners = [&](const PartHit& h) {
        const FaceGeometry::Loop loop = ball->face_loop(h.face, 1.0f);
        Eigen::Vector3f middle = Eigen::Vector3f::Zero();
        for (size_t i = 0; i < loop.size; ++i)
        {
            middle += loop.points[i] / float(loop.size);
        }
        return Vector3d(middle.cast<double>());
    };
    check((corners(*hit) - hit->point).norm() < 0.1 && hit->block == 0 && hit->cell == ball->face_cell(hit->face).cell,
          "and names the element");
    hit = probe.ray(Vector3d(2, 0, 0), x);
    check(part(hit) == 8 && (hit->point - Vector3d(3, 0, 0)).norm() < 0.02, "also on a scaled mesh");
    check(!probe.ray(Vector3d(-4, 3, 0), x), "a ray past everything finds nothing");

    hit = probe.touch(Vector3d(0, 1.05, 0), 0.1);
    check(part(hit) == 7 && (corners(*hit) - Vector3d(0, 1, 0)).norm() < 0.1, "near a surface: touched");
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

void test_labels()
{
    std::cout << "headset: ID labels in the room\n";
    using proc::EntityKind;
    auto mesh = std::make_shared<proc::Mesh64>();
    mesh->points = {0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1};
    mesh->cell_blocks.push_back({"tet", mesh_tools::ElementType(0, 3), {0, 1, 2, 3}, {}});
    LabelSource source;
    const auto faces = std::make_shared<const MeshGeometry>(
        build_mesh_geometry(*mesh, proc::TopologyMode::Boundary, Vector3d::Zero()));
    source.mesh = mesh;
    source.faces = faces;
    source.object = 3;
    source.model(0, 3) = 10.0f; // somewhere else than in the file

    IdLabelSettings settings;
    settings.nodes = settings.edges = settings.faces = settings.elements = true;
    const std::array<SelectionItem, 1> selection = {SelectionItem::make_cell(3, 0, 0)};
    const std::array<SpatialLabelRequest::Pointed, 1> pointed = {{{3, 0}}};
    SpatialLabelRequest request;
    request.sources = {&source, 1};
    request.settings = &settings;
    request.eye = {10.3, 0.3, 4.0};
    request.up = Vector3d::UnitY();
    request.text_angle = 0.02;
    const auto count = [](const SpatialLabels& l, EntityKind kind) {
        return std::count_if(l.labels.begin(), l.labels.end(), [&](const SpatialLabel& e) { return e.kind == kind; });
    };
    const auto off = [&](const SpatialLabels& l) { // of the labels of nodes from the nodes
        double d = 0.0;
        for (const SpatialLabel& e : l.labels)
        {
            if (e.kind == EntityKind::Node)
            {
                d = std::max(d, (e.at - Vector3d(10, 0, 0) - Vector3d(&mesh->points[3 * e.id])).norm());
            }
        }
        return d;
    };
    check(compute_spatial_labels(request).labels.empty(), "nothing selected or pointed at: no labels");
    request.selection = selection;
    SpatialLabels labels = compute_spatial_labels(request);
    check(labels.waiting_for_topology && count(labels, EntityKind::Node) == 4 && count(labels, EntityKind::Edge) == 0,
          "nodes do not wait for the numbering of the edges");

    auto topology = std::make_shared<const proc::MeshTopology>(proc::build_topology(*mesh));
    source.topology = topology;
    source.face_ids = std::make_shared<const std::vector<uint32_t>>(faces->compute_face_ids(*topology));
    labels = compute_spatial_labels(request);
    check(!labels.waiting_for_topology && count(labels, EntityKind::Node) == 4 &&
              count(labels, EntityKind::Edge) == 6 && count(labels, EntityKind::Face) == 4 &&
              count(labels, EntityKind::Element) == 1,
          "a selected tetrahedron has 4 nodes, 6 edges, 4 faces and itself");

    request.selection = {};
    request.pointed = pointed;
    request.eye = {10.3, 0.3, 40.0};
    request.text_angle = 0.001;
    labels = compute_spatial_labels(request);
    check(count(labels, EntityKind::Node) == 3 && count(labels, EntityKind::Edge) == 3 &&
              count(labels, EntityKind::Face) == 1 && count(labels, EntityKind::Element) == 1,
          "a face that is pointed at has 3 nodes and 3 edges");
    check(off(labels) < 0.1 && labels.lines.size() == 3, std::format("they are at their places: {}", off(labels)));
    const double height = labels.labels.front().height;
    request.eye.z() = 80.0;
    check(std::abs(compute_spatial_labels(request).labels.front().height / height - 2.0) < 0.05,
          "twice as large from twice as far");
    settings.hover_target = IdLabelSettings::Target::WholeElement;
    check(count(compute_spatial_labels(request), EntityKind::Edge) == 6, "or the whole element");
    request.selection = selection;
    check(count(compute_spatial_labels(request), EntityKind::Element) == 1, "not twice if it is selected as well");

    // Too small to be read there: on a larger copy that is seen around it, in front of it.
    request.text_angle = 0.02;
    const Vector3d element(10.25, 0.25, 0.25);
    struct Seen
    {
        double closest = 1e30;                 // labels to each other, in heights
        double aside = 0.0, reach = 0.0;       // rad: the middle of the nodes from the element, and around it
        Vector3d towards = Vector3d::Zero();   // the middle, from the eye
        double nearest = 1e30, farthest = 0.0; // labels and lines from the eye
        size_t lines = 0;                      // of the copy
    };
    const auto look = [&](const SpatialLabels& l, size_t from, size_t to) {
        Seen s;
        std::vector<Vector3d> nodes;
        for (size_t i = from; i < to; ++i)
        {
            const SpatialLabel& a = l.labels[i];
            for (size_t j = from; j < to; ++j)
            {
                s.closest = i == j ? s.closest : std::min(s.closest, (a.at - l.labels[j].at).norm() / a.height);
            }
            s.nearest = std::min(s.nearest, (a.at - request.eye).norm());
            s.farthest = std::max(s.farthest, (a.at - request.eye).norm());
            if (a.kind == EntityKind::Node)
            {
                nodes.push_back(a.at - request.eye);
                s.towards += (a.at - request.eye) / 4.0;
            }
        }
        const auto angle = [](const Vector3d& a, const Vector3d& b) {
            return std::acos(std::clamp(a.normalized().dot(b.normalized()), -1.0, 1.0));
        };
        s.aside = angle(s.towards, element - request.eye);
        for (const Vector3d& p : nodes)
        {
            s.reach = std::max(s.reach, angle(p, s.towards));
        }
        for (const SpatialLine& line : l.lines)
        {
            s.lines += line.over ? 1 : 0;
        }
        return s;
    };
    for (const Vector3d& eye : {Vector3d(10.3, 0.3, 80.0), Vector3d(-30.0, 20.0, 40.0), Vector3d(10.0, 90.0, 1.0)})
    {
        request.eye = eye;
        labels = compute_spatial_labels(request);
        const Seen s = look(labels, 0, labels.labels.size());
        const double distance = (element - eye).norm();
        check(labels.labels.size() == 15 && s.closest > 0.7 && s.reach > 0.05 && s.reach < 0.45,
              std::format("a magnified copy: labels {:.2f} heights apart, {:.2f} rad large", s.closest, s.reach));
        check(s.aside < 0.25 * s.reach, std::format("it is seen around its element: {:.3f} rad beside it", s.aside));
        check(s.farthest < distance && s.nearest > 0.4 * distance && s.lines == 6,
              std::format("and lies in front of it: {:.1f} .. {:.1f} of {:.1f}", s.nearest, s.farthest, distance));
    }
    {
        // Two elements next to each other: their copies do not cover each other.
        request.eye = {10.3, 0.3, 80.0};
        auto two = std::make_shared<proc::Mesh64>(*mesh);
        two->points.insert(two->points.end(), {1, 1, 1});
        two->cell_blocks[0].connectivity = {0, 1, 2, 3, 1, 2, 3, 4};
        LabelSource both = source;
        both.mesh = two;
        const auto of_both = std::make_shared<const MeshGeometry>(
            build_mesh_geometry(*two, proc::TopologyMode::Boundary, Vector3d::Zero()));
        const auto numbering = std::make_shared<const proc::MeshTopology>(proc::build_topology(*two));
        both.faces = of_both;
        both.topology = numbering;
        both.face_ids = std::make_shared<const std::vector<uint32_t>>(of_both->compute_face_ids(*numbering));
        const std::array<SelectionItem, 2> neighbors = {SelectionItem::make_cell(3, 0, 1),
                                                        SelectionItem::make_cell(3, 0, 0)};
        request.sources = {&both, 1};
        request.selection = neighbors;
        labels = compute_spatial_labels(request);
        check(labels.labels.size() == 30, "two elements with 15 labels each");
        const Seen a = look(labels, 0, 15), b = look(labels, 15, labels.labels.size());
        const double apart = std::acos(a.towards.normalized().dot(b.towards.normalized()));
        check(a.aside < 0.25 * a.reach && apart > 0.95 * (a.reach + b.reach) && a.lines == 13,
              std::format("side by side: {:.2f} rad apart, {:.2f} and {:.2f} large", apart, a.reach, b.reach));
        request.sources = {&source, 1};
        request.selection = selection;
    }

    // The exploded view: labels are where the smaller element is drawn.
    request.text_angle = 0.0005;
    request.shrink = 0.5f;
    labels = compute_spatial_labels(request);
    double inside = 0.0;
    for (const SpatialLabel& e : labels.labels)
    {
        inside = std::max(inside, (e.at - Vector3d(10.25, 0.25, 0.25)).norm());
    }
    check(inside < 0.5, "in the exploded view they move with the element");

    // All around the place pointed at.
    const auto ball = std::make_shared<const proc::Mesh64>(proc::gen::icosphere(1.0, 2));
    const auto ball_faces =
        std::make_shared<MeshGeometry>(build_mesh_geometry(*ball, proc::TopologyMode::Boundary, Vector3d::Zero()));
    ball_faces->enable_bvh();
    LabelSource round;
    round.mesh = ball;
    round.faces = ball_faces;
    round.object = 3;
    SpatialLabelRequest around;
    around.sources = {&round, 1};
    around.pointed = pointed;
    around.settings = &settings;
    around.eye = {0.0, 0.0, 4.0};
    around.text_angle = 0.005;
    settings = {.nodes = true, .scope = IdLabelSettings::Scope::Everywhere};
    labels = compute_spatial_labels(around);
    std::set<uint32_t> nodes;
    for (const SpatialLabel& e : labels.labels)
    {
        nodes.insert(e.id);
    }
    check(nodes.size() > 8 && nodes.size() == labels.labels.size(),
          std::format("{} nodes around it, each once", nodes.size()));

    // The labels of the window, when it shows what somebody with a headset sees: they follow the head.
    Camera camera;
    camera.head = HeadView{.eye = {0.0f, 0.0f, 4.0f}};
    IdLabelRequest flat;
    flat.camera = &camera;
    flat.viewport = {800.0f, 600.0f};
    flat.sources = {&round, 1};
    flat.settings = &settings;
    IdLabelCache cache;
    check(cache.changed(flat) && !cache.changed(flat), "labels are computed once for the same picture");
    camera.head->eye.x() += 0.001f;
    check(cache.changed(flat) && !cache.changed(flat), "and again when the head moves");
    round.model(0, 3) += 0.001f;
    check(cache.changed(flat) && !cache.changed(flat), "or a mesh");
}

void test_settings()
{
    std::cout << "headset: settings\n";
    HeadsetSettings s;
    s.hands = {.size = 1.25f, .keep_level = true, .turn_step = 45.0f, .speed = 0.5f, .swap_sticks = true};
    s.comfort = Comfort::Strong;
    s.hints = Hints::Never;
    s.label_pointed = false;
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
    check(headset_settings_from_text("") == HeadsetSettings{} && !HeadsetSettings{}.hands.keep_level,
          "no file: the defaults");
}

} // namespace

void test_headset()
{
    test_placement();
    test_whole_scene();
    test_from_afar();
    test_level();
    test_sticks();
    test_undo();
    test_parts();
    test_clicks();
    test_panel();
    test_probe();
    test_labels();
    test_settings();
}

#include "headset_test.hpp"

#include "check.hpp"
#include "immersive/headset/headset_settings.hpp"
#include "immersive/headset/panel_view.hpp"
#include "immersive/headset/picture_pace.hpp"
#include "immersive/headset/picture_rates.hpp"
#include "immersive/headset/picture_times.hpp"
#include "immersive/headset/placement.hpp"
#include "immersive/headset/room_panel.hpp"
#include "immersive/headset/scene_hands.hpp"
#include "immersive/headset/scene_probe.hpp"
#include "labels/spatial_labels.hpp"
#include "platform/gpu_load.hpp"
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
#include <string>
#include <thread>
#include <utility>
#include <vector>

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
        const Vector3d by_model = (p.model_of(hand) * local.homogeneous()).head<3>();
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
    check(model < 1e-9, std::format("things in the room are drawn in the scene: {}", model));
    check(image < 1e-3 && stereo, std::format("an eye's picture: {}", image));

    // Both eyes look at the same place, a meter away.
    const Isometry3d somebody = pose({0.3, 1.6, -0.2}, random_turn(3.0));
    Vector3d met[2];
    for (const int i : {0, 1})
    {
        const Isometry3d turned =
            pose(Vector3d::Zero(), Quaterniond(Eigen::AngleAxisd(i ? 0.1 : -0.1, Vector3d::UnitY())));
        const EyeView eye{.pose = somebody * pose({i ? 0.032 : -0.032, 0.0, 0.0}) * turned};
        const Eigen::Vector2d gaze = resting_gaze(eye, somebody).cast<double>();
        const Vector3d way = turned.linear() * Vector3d(gaze.x(), gaze.y(), -1.0);
        met[i] = Vector3d(i ? 0.032 : -0.032, 0.0, 0.0) - way / way.z();
    }
    check((met[0] - met[1]).norm() < 1e-6 && (met[0] - Vector3d(0.0, -0.1763, -1.0)).norm() < 1e-3,
          "the eyes meet a bit below straight ahead");
    check(resting_gaze(EyeView{.pose = pose({0.0, 0.0, -5.0})}, Isometry3d::Identity()).norm() == 0.0f,
          "no head: ahead");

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

// A scene of spheres (parts 1, 2, ...), or a landscape, and somebody with two hands.
struct Rig
{
    struct Part
    {
        ObjectId id;
        Vector3d center;
        double radius;
        double corners = 0.0; // its bounding sphere is that much larger, as around a box
    };
    std::vector<Part> parts{{1, {10.0, 0.0, 0.0}, 3.0}, {2, {-4.0, 0.0, 0.0}, 5.0}};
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
        begin();
    }
    explicit Rig(std::vector<Part> some) : parts(std::move(some))
    {
        Eigen::AlignedBox3d box;
        for (const Part& part : parts)
        {
            box.extend(Vector3d(part.center.array() - part.radius - part.corners));
            box.extend(Vector3d(part.center.array() + part.radius + part.corners));
        }
        center = box.center();
        radius = 0.0;
        for (const Part& part : parts)
        {
            radius = std::max(radius, (part.center - center).norm() + part.radius + part.corners);
        }
        begin();
    }
    void begin()
    {
        hands.settings.smoothing = 0.0f; // (the tests look at every single step; test_smoothing())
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
        for (const Part& part : parts)
        {
            p.parts.push_back({part.id, part.center, part.radius + part.corners});
        }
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
        const Part& part = parts[id - 1];
        const auto it = hands.parts().find(id);
        return in_room(it == hands.parts().end() ? part.center : Vector3d(it->second * part.center));
    }
};

// to_picture.glsl, on the CPU
Eigen::Vector4f as_shader(const ToPicture& to, const Eigen::Vector3f& position)
{
    const auto row = [&](size_t i) { return Eigen::Vector4f(Eigen::Map<const Eigen::Vector4f>(&to.rows[4 * i])); };
    const Eigen::Vector4f near = row(3);
    const Eigen::Vector4f p = Eigen::Vector3f(position - near.head<3>()).homogeneous();
    const float w = row(2).dot(p);
    return {row(0).dot(p), row(1).dot(p), near.w() * w + to.depth_offset, w};
}

// Somebody stands in a scene that is kilometers wide, far from the origin of its coordinates. What is near them must
// not shake because floats end there.
void test_huge_scene()
{
    std::cout << "headset: in a huge scene\n";
    double prop = 0.0, corner = 0.0, depth = 0.0;
    for (int i = 0; i < 500; ++i)
    {
        Placement p;
        p.rotation = random_turn(3.0);
        p.scale = 2000.0; // of a mesh with a radius of 1
        const Vector3d where = random_vector(10.0);
        p.position = Vector3d(0.0, 1.6, 0.0) - p.scale * (p.rotation * where);
        const EyeView eye{.pose = pose(Vector3d(0.0, 1.6, 0.0) + random_vector(0.05), random_turn(3.0)),
                          .center = {0.2f, -0.1f},
                          .half = {1.1f, 1.0f}};
        const ClipRange clip{0.05, 5000.0};
        const Frustum f = eye_frustum(eye, p, clip);
        const auto off = [&](const Eigen::Vector4f& shown, const Vector3d& room) { // px, of 2200
            const Vector3d v = eye.pose.inverse() * room;
            const Eigen::Vector2d at((v.x() / -v.z() - eye.center.x()) / eye.half.x(),
                                     -(v.y() / -v.z() - eye.center.y()) / eye.half.y());
            const double z = clip.far / (clip.far - clip.near) * (1.0 - clip.near / -v.z());
            depth = std::max(depth, std::abs(shown.z() / shown.w() - z));
            return 1100.0 * ((shown.head<2>() / shown.w()).cast<double>() - at).norm();
        };
        const Vector3d ahead = eye.pose * Vector3d(uniform(-0.2, 0.2), uniform(-0.2, 0.2), -uniform(0.2, 1.0));
        // a controller
        const Isometry3d hand = pose(ahead, random_turn(3.0));
        const Vector3d local = random_vector(0.05);
        prop = std::max(prop, off(as_shader(f.to_picture(p.model_of(hand)), local.cast<float>()), hand * local));
        // a corner of the mesh: it is where its rounded coordinates say, but does not move there
        const Eigen::Vector3f rounded = p.to_scene(ahead).cast<float>();
        corner = std::max(corner, off(as_shader(f.to_picture(Eigen::Matrix4d::Identity()), rounded),
                                      p.to_room(rounded.cast<double>())));
    }
    check(prop < 0.01, std::format("a controller is at most {:.4f} px off", prop));
    check(corner < 0.01, std::format("a corner of the mesh is at most {:.4f} px off", corner));
    check(depth < 1e-6, std::format("the depth is at most {} off", depth));
}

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

        // So does the other stick, which flies: up and down along the ray, but not to the side around an object.
        const Placement then = r.hands.placement();
        r.stick(0, -1.0f, 0.2f, 45);
        const double back = turned(then, r.hands.placement());
        check((r.in_room(r.center) - middle).norm() < 1e-9 && std::abs(back + angle) < 1.0 && r.hands.motion() == 0.0,
              std::format("the other stick turns it, too: {} degrees", back));
        r.stick(0, 0.2f, 0.0f, 20);
        check(r.difference(then) > 0.0 && (r.in_room(r.center) - middle).norm() < 1e-6,
              "a little to the side: nothing");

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
        const SceneHands standing = r.hands;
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
        r.primary(1);
        check(r.hands.untouched(), "A still puts the scene in front of the viewer");
        r.hands = standing;
        r.hands.settings.swap_sticks = true;
        r.state[1].secondary = true;
        r.step(30);
        r.state[1].secondary = false;
        r.step();
        check(risen().y() > 0.05, "the other hand flies: its buttons are up and down");
        r.primary(0);
        check(r.hands.untouched(), "and X does what A did");
        r.hands = standing;
        r.hands.settings.swap_sticks = true;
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

// The stick that turns, pressed in.
void test_pressed_stick()
{
    std::cout << "headset: a stick that is pressed in\n";
    const auto press = [](Rig& r, int hand, bool on) {
        r.state[size_t(hand)].stick_in = on;
        bool clicked = false;
        for (int i = 0; i < 5; ++i)
        {
            r.step();
            clicked = clicked || r.feedback.stick_click;
        }
        return clicked;
    };
    const auto push = [](Rig& r, int hand, float x, float y, int frames) {
        r.state[size_t(hand)].stick = {x, y};
        bool clicked = false;
        for (int i = 0; i < frames; ++i)
        {
            r.step();
            clicked = clicked || r.feedback.stick_click;
        }
        return clicked;
    };
    {
        Rig r;
        const Placement before = r.hands.placement();
        check(!press(r, 1, true) && press(r, 1, false), "a click, when it is let go");
        check(!press(r, 0, true) && !press(r, 0, false), "not with the stick that flies");
        press(r, 1, true);
        push(r, 1, 0.3f, -0.3f, 10); // (a thumb that presses it moves it a bit)
        push(r, 1, 0.0f, 0.0f, 1);
        check(press(r, 1, false) && r.difference(before) == 0.0, "nothing moves with it");
        r.state[1].busy = true;
        press(r, 1, true);
        check(!press(r, 1, false), "not while it is with the menu");
        r.state[1].busy = false;
        press(r, 1, true);
        r.state[1].tracked = false;
        r.step();
        r.state[1].tracked = true;
        check(!press(r, 1, false), "nor if the controller got lost");
        r.hands.settings.swap_sticks = true;
        press(r, 0, true);
        check(press(r, 0, false), "the left one if the right one flies");
    }
    {
        // Meanwhile the other stick turns it. Pushed up, the top goes away from the viewer and the front goes up:
        // around an axis across the view.
        Rig r;
        r.head = pose({0.4, 1.7, 0.6});
        const Vector3d middle = r.in_room(r.center);
        Vector3d ahead = middle - r.head.translation();
        ahead.y() = 0.0;
        ahead.normalize();
        const Placement before = r.hands.placement();
        const SceneHands start = r.hands;
        const Vector3d top = before.to_scene(middle + 0.2 * Vector3d::UnitY());
        const Vector3d front = before.to_scene(middle - 0.2 * ahead);
        press(r, 1, true);
        push(r, 0, 0.0f, 1.0f, 30);
        const auto turning = r.hands.turning();
        check(turning && std::abs(turning->axis.dot(ahead)) < 1e-9 && std::abs(turning->axis.y()) < 1e-9 &&
                  std::abs(turning->axis.norm() - 1.0) < 1e-9 && (turning->center - middle).norm() < 1e-9,
              "the axis is horizontal, across the view, and shown");
        check(!press(r, 1, false), "that was no click");
        const Quaterniond then = r.hands.placement().rotation;
        push(r, 0, 0.0f, 1.0f, 5);
        check(then.angularDistance(r.hands.placement().rotation) > 0.01 && r.hands.placement().scale == before.scale,
              "it goes on when the pressed one is let go");
        push(r, 0, 0.0f, 0.0f, 2);
        const Vector3d now = r.in_room(top) - middle;
        check((r.in_room(r.center) - middle).norm() < 1e-9 && now.dot(ahead) > 0.05 && now.y() > 0.0 &&
                  (r.in_room(front) - middle).y() > 0.05,
              std::format("the top goes {:.2f} m away from the viewer", now.dot(ahead)));
        r.primary(1);
        check((r.hands.placement().rotation * Vector3d::UnitY()).y() > 1.0 - 1e-9, "A puts it upright again");
        r.hands = start;

        const auto turned = [&](float x, float y) -> Vector3d {
            const SceneHands saved = r.hands;
            const Quaterniond from = saved.placement().rotation;
            push(r, 0, x, y, 20);
            push(r, 0, 0.0f, 0.0f, 2);
            const Eigen::AngleAxisd turn(r.hands.placement().rotation * from.conjugate());
            r.hands = saved;
            return turn.angle() * turn.axis();
        };
        press(r, 1, true);
        const Vector3d side = turned(1.0f, 0.0f), up = turned(0.0f, 1.0f), both = turned(0.7f, 0.7f);
        press(r, 1, false);
        const Vector3d alone = turned(1.0f, 0.0f);
        check((side - alone).norm() < 1e-9 && side.y() > 0.1 && side.cross(Vector3d::UnitY()).norm() < 1e-9,
              "to the side as always");
        check(std::abs(up.norm() - side.norm()) < 1e-9 && both.normalized().dot((side + up).normalized()) > 1.0 - 1e-9,
              "and every way between");
        r.step(60);
        push(r, 0, 0.0f, 1.0f, 30);
        push(r, 0, 0.0f, 0.0f, 2);
        check(r.hands.placement().rotation.angularDistance(before.rotation) < 1e-6 && r.difference(before) > 0.05,
              "without the other one it flies");
    }
    {
        // The pressed one does nothing itself, until it is back in the middle.
        Rig r;
        const Placement before = r.hands.placement();
        press(r, 1, true);
        push(r, 1, 0.3f, 0.9f, 20);
        check(!press(r, 1, false) && r.difference(before) == 0.0, "the pressed one is pushed: nothing, and no click");
        push(r, 1, 0.0f, 0.0f, 1);
        push(r, 1, 0.0f, 1.0f, 10);
        check(r.hands.placement().scale > 1.02 * before.scale, "then it enlarges as always");
        const double scale = r.hands.placement().scale;
        check(!press(r, 1, true) && !press(r, 1, false) && r.hands.placement().scale > scale,
              "it goes on with that when it gets pressed in on the way");
        push(r, 1, 0.0f, 0.0f, 2);
        r.state[1].tracked = false;
        r.state[1].stick_in = true;
        r.step(5);
        r.state[1].tracked = true;
        check(!press(r, 1, false), "pressed in out of sight: no click");
        press(r, 1, true);
        r.state[1].tracked = false;
        push(r, 0, 0.0f, 1.0f, 10);
        check(r.hands.turning() && r.hands.turning()->axis.y() == 0.0, "but it can be held there");
    }
    {
        // Both at the same time, in either order. But who flies and clicks goes on flying.
        Rig r;
        push(r, 0, 0.0f, 1.0f, 8);
        press(r, 1, true);
        check(r.hands.turning().has_value(), "pushed a moment before the other one is pressed in");
        press(r, 1, false);
        Rig flying;
        push(flying, 0, 0.0f, 0.5f, 40);
        const Placement before = flying.hands.placement();
        check(!press(flying, 1, true) && !flying.hands.turning() && press(flying, 1, false) &&
                  flying.difference(before) > 0.01,
              "a click while flying");
        Rig swapped;
        swapped.hands.settings.swap_sticks = true;
        press(swapped, 0, true);
        push(swapped, 1, 0.0f, 1.0f, 10);
        check(swapped.hands.turning() && !press(swapped, 0, false), "the other way round if the right one flies");
    }
    {
        // The stick that flies has a click of its own.
        const auto press_flying = [](Rig& r, bool on) {
            r.state[0].stick_in = on;
            bool clicked = false;
            for (int i = 0; i < 5; ++i)
            {
                r.step();
                clicked = clicked || r.feedback.flying_stick_click;
            }
            return clicked;
        };
        Rig r;
        const Placement before = r.hands.placement();
        check(!press_flying(r, true) && press_flying(r, false), "of the other stick");
        press_flying(r, true);
        push(r, 0, 0.3f, -0.3f, 10);
        push(r, 0, 0.0f, 0.0f, 1);
        check(press_flying(r, false) && r.difference(before) == 0.0, "nothing flies with it");
        press_flying(r, true);
        push(r, 0, 0.0f, 1.0f, 20);
        check(r.difference(before) > 0.05 && !press_flying(r, false), "pressed in and pushed, it flies: no click");
        push(r, 0, 0.0f, 0.0f, 2);
        Rig inside;
        inside.hands.true_size(2.0, inside.head, inside.probe());
        inside.step(40);
        push(inside, 0, 0.0f, 1.0f, 20);
        const Placement on_the_way = inside.hands.placement();
        check(!press_flying(inside, true) && inside.difference(on_the_way) > 0.05 && !press_flying(inside, false),
              "pressed in on the way through the scene: it goes on");

        // Both pressed in, in whatever order: that is for the headset's software.
        for (const int first : {0, 1})
        {
            for (const int last : {0, 1})
            {
                Rig both;
                bool clicked = false;
                for (const auto& [hand, on] :
                     {std::pair{first, true}, {1 - first, true}, {1 - last, false}, {last, false}})
                {
                    both.state[size_t(hand)].stick_in = on;
                    for (int i = 0; i < 5; ++i)
                    {
                        both.step();
                        clicked = clicked || both.feedback.stick_click || both.feedback.flying_stick_click;
                    }
                }
                check(!clicked, "both sticks: no click");
                check(!press(both, 1, true) && press(both, 1, false), "the next one is one again");
            }
        }
    }
    {
        // Straight below the viewer there is no direction to it: across their view then.
        Rig r;
        r.head = pose(r.in_room(r.center) + Vector3d(0.0, 1.0, 0.0));
        press(r, 1, true);
        push(r, 0, 0.0f, -1.0f, 10);
        check(r.hands.turning() && (r.hands.turning()->axis - Vector3d::UnitX()).norm() < 1e-9, "below the viewer");
    }
    {
        // The world around the viewer stays upright, and what is kept level.
        Rig r;
        r.hands.true_size(2.0, r.head, r.probe());
        r.step(40);
        const Placement before = r.hands.placement();
        press(r, 1, true);
        push(r, 0, 0.0f, 1.0f, 20);
        check(before.rotation.angularDistance(r.hands.placement().rotation) < 1e-9 && r.difference(before) > 0.05,
              "in the scene it flies");
        push(r, 0, 0.0f, 0.0f, 2);
        check(press(r, 1, false), "and that is still a click");
        Rig level;
        level.hands.settings.keep_level = true;
        level.step(60);
        const Placement start = level.hands.placement();
        press(level, 1, true);
        push(level, 0, 0.0f, 1.0f, 20);
        check(level.difference(start) < 1e-9, "one that is kept level does not tilt");
        push(level, 0, 0.0f, 0.0f, 2);
        push(level, 0, 1.0f, 0.5f, 20);
        const Vector3d up = level.hands.placement().rotation * Vector3d::UnitY();
        check(up.y() > 1.0 - 1e-9 && level.difference(start) > 0.05, "but it turns");
    }
}

// What is held follows the hand, but not its trembling.
// A ball with a hollow in it, not in its middle.
struct Cave
{
    double radius = 10.0, hollow = 2.5;
    Vector3d middle{3.0, 1.0, -2.0};

    SceneProbe probe() const
    {
        SceneProbe p;
        p.radius = radius;
        p.ray = [*this](const Vector3d& o, const Vector3d& d) -> std::optional<PartHit> {
            double nearest = 1e30;
            for (const auto& [center, r] : {std::pair{Vector3d(Vector3d::Zero()), radius}, std::pair{middle, hollow}})
            {
                const double b = (o - center).dot(d), disc = b * b - (o - center).squaredNorm() + r * r;
                for (const double t : {-b - std::sqrt(std::max(disc, 0.0)), -b + std::sqrt(std::max(disc, 0.0))})
                {
                    nearest = disc > 0.0 && t > 1e-9 ? std::min(nearest, t) : nearest;
                }
            }
            return nearest < 1e30 ? std::optional(PartHit{1, o + nearest * d}) : std::nullopt;
        };
        p.touch = [*this](const Vector3d& at, double reach) -> std::optional<PartHit> { // (also in what is solid)
            const bool solid = at.norm() < radius + reach && (at - middle).norm() > hollow - reach;
            return solid ? std::optional(PartHit{1, at}) : std::nullopt;
        };
        p.parts.push_back({1, Vector3d::Zero(), radius});
        return p;
    }
    // m, from the viewer's head to the wall; negative: they are somewhere else
    double space(const Placement& placement, const Isometry3d& head) const
    {
        return (hollow - (placement.to_scene(head.translation()) - middle).norm()) * placement.scale;
    }
};

// Things turn around themselves, wherever they are, and stay where they are meanwhile.
void test_turning_center()
{
    std::cout << "headset: what a stick turns, and around what\n";
    // Turns with both sticks. How far the part goes away from its place (m), and by how much it is turned (degrees).
    struct Turned
    {
        double away = 0.0, angle = 0.0;
    };
    const auto turn = [](Rig& r, ObjectId part, int hand, int frames = 20) {
        const Vector3d before = r.part_in_room(part);
        const Quaterniond from = r.hands.placement().rotation;
        Turned out;
        r.state[size_t(hand)].stick = {1.0f, 0.0f};
        for (int i = 0; i < frames; ++i)
        {
            r.step();
            out.away = std::max(out.away, (r.part_in_room(part) - before).norm());
        }
        r.stick(hand, 0.0f, 0.0f, 1);
        out.angle = from.angularDistance(r.hands.placement().rotation) * 180.0 / std::numbers::pi;
        return out;
    };
    const auto check_turns = [&](Rig& r, ObjectId part, const std::string& name) {
        for (const int hand : {1, 0})
        {
            const Turned t = turn(r, part, hand);
            check(t.away < 1e-6 && t.angle > 3.0,
                  std::format("{}, {} stick: it goes {:.2f} m away, turned by {:.0f} degrees", name,
                              hand ? "right" : "left", t.away, t.angle));
        }
    };
    {
        // The only mesh, taken out with the trigger and put down somewhere else.
        Rig r({{1, {500.0, 20.0, -90.0}, 3.0}});
        const Vector3d in_front = r.part_in_room(1);
        check_turns(r, 1, "a mesh far from the origin of its file");
        r.put(1, in_front + Vector3d(0.0, 0.0, 3.0 * r.hands.placement().scale + 0.04));
        r.step();
        r.trigger(1, true);
        r.move(1, pose(r.state[1].grip.translation() + Vector3d(1.2, 0.3, 0.8), random_turn(0.5)), 0.5);
        r.trigger(1, false);
        r.put(1, {0.3, 1.2, -0.1});
        r.step(30);
        check((r.part_in_room(1) - in_front).norm() > 1.0, "it was put down over there");
        check_turns(r, 1, "a mesh that was taken out");
        r.primary(1);
        check((r.part_in_room(1) - in_front).norm() < 1e-6,
              std::format("A brings that mesh, not its empty place: {:.2f} m", (r.part_in_room(1) - in_front).norm()));
    }
    {
        // Two meshes with other coordinates: far apart, and what is of interest is a small part of the scene.
        Rig r({{1, {3.0, -18.0, -1314.0}, 29.0}, {2, {1.5, 1.5, 1.5}, 2.6}});
        r.aim_at(1, {0.3, 1.2, -0.1}, r.part_in_room(1));
        while (r.hands.placement().scale * 29.0 < 0.3) // enlarged where the hand points
        {
            r.aim_at(1, {0.3, 1.2, -0.1}, r.part_in_room(1));
            r.stick(1, 0.0f, 1.0f, 5);
        }
        r.aim_at(1, {0.3, 1.2, -0.1}, r.part_in_room(1));
        r.aim_at(0, {-0.3, 1.2, -0.1}, r.part_in_room(1));
        check_turns(r, 1, "one of two meshes that are far apart");
        r.put(0, {-0.3, 1.2, -0.1}, random_turn(0.0));
        r.put(1, {0.3, 1.2, -0.1}, Quaterniond(Eigen::AngleAxisd(2.0, Vector3d::UnitX())));
        r.head.linear() = Quaterniond::FromTwoVectors(-Vector3d::UnitZ(), r.part_in_room(1) - r.head.translation())
                              .toRotationMatrix();
        r.step();
        check_turns(r, 1, "the one the viewer looks at");
    }
    for (const auto& [size, distance] : {std::pair{1.6, 0.8}, std::pair{3.0, 0.8}, std::pair{3.0, 1.2}})
    {
        // Enlarged (m, its radius). A box, seen from beside it: the head may be in its bounding sphere, but not in it.
        Rig r({{1, {0.0, 0.0, 0.0}, 1.0, 0.8}});
        r.hands.true_size(size / 1.8, r.head, r.probe());
        r.step(40);
        const Vector3d middle = r.part_in_room(1);
        r.head.translation() = middle + Vector3d(0.0, 0.0, distance * size);
        for (const int hand : {0, 1})
        {
            r.aim_at(hand, r.head.translation() + Vector3d(hand ? 0.3 : -0.3, -0.4, -0.2), middle);
        }
        check_turns(r, 1, std::format("an object of {:.1f} m, the viewer {:.1f} m away", 2.0 * size, distance * size));
        r.state[1].stick = {1.0f, 0.0f};
        r.step();
        check(r.hands.turning() && (r.hands.turning()->center - middle).norm() < 1e-6 && r.hands.motion() > 0.9,
              "the axis is shown, and the view narrows");
        r.stick(1, 0.0f, 0.0f, 1);
        check(!r.hands.turning(), "until the stick is let go");
    }
    {
        // The scene of two balls: what turns is all of it, wherever the hands point, until one is taken out.
        Rig r;
        const auto axis = [&](int hand) {
            const auto thing = r.hands.turned_by(r.state[size_t(hand)], r.head, r.probe());
            return thing ? thing->center : Vector3d(1e9, 0.0, 0.0);
        };
        r.aim_at(1, {0.4, 1.2, 0.5}, r.part_in_room(1));
        r.aim_at(0, {-0.4, 1.2, 0.5}, r.part_in_room(2));
        check((axis(0) - r.center).norm() < 1e-12 && (axis(1) - r.center).norm() < 1e-12,
              "they lie together: one axis");
        r.put(1, r.part_in_room(1) + Vector3d(0.0, 0.0, 3.0 * r.hands.placement().scale + 0.04));
        r.step();
        r.trigger(1, true);
        r.move(1, pose(r.state[1].grip.translation() + Vector3d(0.5, 0.0, 0.0)), 0.3);
        check((axis(1) - r.parts[1].center).norm() < 1e-9, "one held in the hand: the axis is that of the other one");
        r.trigger(1, false);
        const Vector3d out = r.hands.parts().at(1) * r.parts[0].center;
        r.aim_at(1, {0.4, 1.2, 0.5}, r.part_in_room(1));
        check((axis(1) - out).norm() < 1e-9 && (axis(0) - r.parts[1].center).norm() < 1e-9,
              "taken out: each around itself, as the hand points");

        // It points somewhere else while it turns: the axis stays.
        r.state[1].stick = {1.0f, 0.0f};
        r.step(3);
        const Vector3d there = r.part_in_room(1);
        r.put(1, {0.4, 1.2, 0.5}, Quaterniond(Eigen::AngleAxisd(1.5, Vector3d::UnitX())));
        r.step(20);
        check((r.part_in_room(1) - there).norm() < 1e-9, "the axis stays while it turns");
        r.stick(1, 0.0f, 0.0f, 1);
    }
    {
        // Somebody who stands in the scene turns themselves, whatever they point at: a landscape, a cave.
        const Country country(1, hills);
        Rig r(&country);
        for (const double radius : {3.0, 80.0})
        {
            r.hands.true_size(radius / r.radius, r.head, r.probe());
            r.step(40);
            check(!r.hands.turned_by(r.state[1], r.head, r.probe()),
                  std::format("they stand in a landscape of {:.0f} m", radius));
        }
        const Cave cave;
        SceneHands hands;
        hands.place(r.head, Quaterniond::Identity(), cave.probe());
        check(hands.turned_by(r.state[1], r.head, cave.probe()).has_value(), "a ball in front of the viewer");
        for (const double radius : {1.2, 8.0})
        {
            hands.true_size(radius / cave.radius, r.head, cave.probe());
            hands.go_inside(r.head, cave.probe());
            for (int i = 0; i < 60; ++i)
            {
                hands.update(Rig::dt, r.head, {}, cave.probe());
            }
            check(!hands.turned_by(r.state[1], r.head, cave.probe()), "they are in its hollow");
        }
    }
}

void test_smoothing()
{
    std::cout << "headset: a calm hand\n";
    const auto shake = [](double t, double size) { // about 1.4 mm and 0.4 degrees, 7 to 11 times per second
        const double a = 2.0 * std::numbers::pi * t;
        const Vector3d way(std::sin(7.1 * a), std::sin(9.3 * a + 1.0), std::sin(10.7 * a + 2.0));
        const Vector3d turn(std::sin(8.3 * a + 0.5), std::sin(7.7 * a + 2.5), std::sin(9.9 * a));
        return pose(size * 0.0014 * way, Quaterniond(Eigen::AngleAxisd(
                                             size * 0.4 * std::numbers::pi / 180.0 * turn.norm(), turn.normalized())));
    };
    // How far a point of the scene, a meter from the hand, moves per second while a hand trembles.
    const auto unrest = [&](float smoothing, double rate, bool both, bool stick, double size = 1.0) {
        Rig r;
        r.hands.settings.smoothing = smoothing;
        r.put(0, r.in_room(r.center) - Vector3d(0.1, 0.0, 0.0));
        r.put(1, r.in_room(r.center) + Vector3d(0.1, 0.0, 0.0));
        r.step();
        const Isometry3d still[2] = {r.state[0].grip, r.state[1].grip};
        const Vector3d point = r.hands.placement().to_scene(r.in_room(r.center) + Vector3d(0.0, 1.0, 0.0));
        double moved = 0.0;
        for (int i = 0; i < int(3.0 * rate); ++i)
        {
            const double t = double(i) / rate;
            r.state[0].squeeze = 1.0f;
            r.state[1].squeeze = both ? 1.0f : 0.0f;
            r.state[1].stick.y() = stick ? 0.3f : 0.0f;
            for (size_t h = 0; h < 2; ++h)
            {
                r.state[h].grip = r.state[h].aim = still[h] * shake(t + 0.3 * double(h), size);
            }
            const Vector3d before = r.in_room(point);
            r.hands.update(1.0 / rate, r.head, r.state, r.probe());
            moved += t > 1.0 ? (r.in_room(point) - before).norm() : 0.0;
        }
        return moved / 2.0;
    };
    for (const bool both : {false, true})
    {
        const std::string name = both ? "two hands: " : "one hand: ";
        const double none = unrest(0.0f, 90.0, both, false), some = unrest(1.0f, 90.0, both, false),
                     more = unrest(3.0f, 90.0, both, false);
        check(none > 0.2, std::format("{}without smoothing it shakes: {:.2f} m/s", name, none));
        check(some < 0.2 * none, std::format("{}the scene shakes with {:.3f} instead of {:.3f} m/s", name, some, none));
        check(more < 0.6 * some, std::format("{}more smoothing: {:.3f} instead of {:.3f} m/s", name, more, some));
        // Trembling twice as much as a hand does (or moving a bit): higher numbers count that as trembling, too.
        const double wild3 = unrest(3.0f, 90.0, both, false, 5.0), wild10 = unrest(10.0f, 90.0, both, false, 5.0);
        check(wild10 < 0.7 * wild3, std::format("{}wild: {:.3f} instead of {:.3f} m/s", name, wild10, wild3));
        for (const double rate : {45.0, 180.0})
        {
            const double here = unrest(1.0f, rate, both, false);
            check(here < 1.7 * some && here > 0.5 * some,
                  std::format("{}{} pictures per second: {:.3f} instead of {:.3f} m/s", name, rate, here, some));
        }
    }

    // Moving on purpose: it stays with the hand, and arrives there.
    Rig r;
    r.hands.settings.smoothing = 1.0f;
    r.put(0, r.in_room(r.center));
    r.step();
    const Vector3d held = r.hands.placement().to_scene(SceneHands::palm(r.state[0]));
    const Quaterniond before = r.hands.placement().rotation;
    const Quaterniond hand_before(r.state[0].grip.linear());
    r.squeeze(0, true);
    double lag = 0.0, lag_turn = 0.0;
    const Isometry3d from = r.state[0].grip;
    for (int i = 1; i <= 90; ++i) // half a meter and 60 degrees in a second
    {
        const Isometry3d step = pose({0.5 * i / 90.0, 0.0, 0.0});
        r.state[0].grip = r.state[0].aim =
            step * from * Eigen::AngleAxisd(i / 90.0 * std::numbers::pi / 3.0, Vector3d::UnitY());
        r.step();
        lag = std::max(lag, (r.in_room(held) - SceneHands::palm(r.state[0])).norm());
        const Quaterniond turned = r.hands.placement().rotation * before.conjugate();
        lag_turn =
            std::max(lag_turn, turned.angularDistance(Quaterniond(r.state[0].grip.linear()) * hand_before.conjugate()));
    }
    lag_turn *= 180.0 / std::numbers::pi;
    check(lag > 1e-4 && lag < 0.025 && lag_turn < 2.5,
          std::format("it is {:.1f} mm and {:.1f} degrees behind the hand", 1e3 * lag, lag_turn));
    r.step(180);
    lag = (r.in_room(held) - SceneHands::palm(r.state[0])).norm();
    check(lag < 5e-4, std::format("it arrives: {:.2f} mm", 1e3 * lag));

    // Letting go and grabbing again, or a hand the headset has lost for a while: nothing jumps.
    const auto still = [&](const std::string& what) {
        const Placement was = r.hands.placement();
        r.step();
        check(r.difference(was) < 2e-3, std::format("{}: nothing jumps: {:.1f} mm", what, 1e3 * r.difference(was)));
    };
    r.state[0].squeeze = 0.0f;
    still("letting go");
    r.put(0, SceneHands::palm(r.state[0]) + Vector3d(0.02, 0.01, 0.0));
    r.step(10);
    r.state[0].squeeze = 1.0f;
    still("grabbing");
    still("holding");
    r.state[0].tracked = false;
    still("lost");
    r.state[0].tracked = true;
    r.state[0].grip.translation() += Vector3d(0.3, 0.0, 0.0);
    r.state[0].aim = r.state[0].grip;
    still("found again elsewhere");
}

// Like something heavy: it starts and stops softly, and glides on when it is let go.
void test_soft_movements()
{
    std::cout << "headset: soft movements\n";
    const auto rig = [](float smoothing) {
        Rig r;
        r.hands.settings.smoothing = smoothing;
        r.hands.settings.smooths = SceneHands::Smooths::EveryMovement;
        r.put(0, r.in_room(r.center));
        r.step();
        return r;
    };
    const auto behind = [](const Rig& r, const Vector3d& held) { // m
        return (r.in_room(held) - SceneHands::palm(r.state[0])).norm();
    };
    double lag_before = 0.0;
    for (const float smoothing : {1.0f, 3.0f, 10.0f})
    {
        Rig r = rig(smoothing);
        const Vector3d held = r.hands.placement().to_scene(SceneHands::palm(r.state[0]));
        r.squeeze(0, true);
        // Half a meter per second, for as long as it takes to come along
        const Isometry3d from = r.state[0].grip;
        const double seconds = 1.0 + 0.6 * smoothing;
        double fastest = 0.0, jerk = 0.0, speed_before = 0.0;
        for (int i = 1; i <= int(seconds / Rig::dt); ++i)
        {
            const Vector3d was = r.in_room(held);
            r.state[0].grip = r.state[0].aim = pose({0.5 * i * Rig::dt, 0.0, 0.0}) * from;
            r.step();
            const double speed = (r.in_room(held) - was).norm() / Rig::dt;
            fastest = std::max(fastest, speed);
            jerk = std::max(jerk, std::abs(speed - speed_before));
            speed_before = speed;
        }
        const double lag = behind(r, held);
        check(std::abs(lag / 0.5 - 0.1 * smoothing) < 0.01 * smoothing + 0.006,
              std::format("smoothing {}: {:.0f} ms behind the hand", smoothing, 1e3 * lag / 0.5));
        check(fastest < 0.501 && jerk < 0.5 / smoothing * 0.2,
              std::format("up to {:.3f} m/s, {:.3f} m/s from picture to picture", fastest, jerk));
        check(lag > lag_before, "more smoothing, more behind");
        lag_before = lag;

        // Letting go: on to where the hand was, wherever that goes, and not beyond.
        const Vector3d hand = SceneHands::palm(r.state[0]);
        r.state[0].squeeze = 0.0f;
        double nearest = lag, beyond = 0.0, first = -1.0;
        for (int i = 0; i < int((1.0 + smoothing) / Rig::dt); ++i)
        {
            const Vector3d was = r.in_room(held);
            r.step();
            r.state[0].grip.translation() += Vector3d(0.0, 0.01, 0.0);
            first = first < 0.0 ? (r.in_room(held) - was).norm() / Rig::dt : first;
            nearest = (r.in_room(held) - hand).norm();
            beyond = std::max(beyond, (r.in_room(held) - hand).x());
        }
        check(std::abs(first - 0.5) < 0.05, std::format("it keeps its speed at first: {:.2f} m/s", first));
        check(nearest < 1e-3 && beyond < 1e-3,
              std::format("and arrives: {:.2f} mm, {:.2f} mm too far", 1e3 * nearest, 1e3 * beyond));
        const Placement there = r.hands.placement();
        r.step(20);
        check(r.difference(there) == 0.0, "then it rests");
    }

    // Turning by 90 degrees within half a second
    {
        Rig r = rig(2.0f);
        const Quaterniond before = r.hands.placement().rotation;
        r.squeeze(0, true);
        const Isometry3d from = r.state[0].grip;
        r.move(0, from * Eigen::AngleAxisd(0.5 * std::numbers::pi, Vector3d::UnitX()), 0.5);
        const auto turned = [&] {
            return (r.hands.placement().rotation * before.conjugate()).angularDistance(Quaterniond::Identity());
        };
        check(turned() > 0.3 && turned() < 1.3, std::format("on its way: {:.2f}", turned()));
        r.step(180);
        check(std::abs(turned() - 0.5 * std::numbers::pi) < 1e-3, std::format("turned: {:.4f}", turned()));
    }

    // Caught while it glides: it stays with the hand.
    {
        Rig r = rig(5.0f);
        r.squeeze(0, true);
        r.move(0, pose({0.5, 0.0, 0.0}) * r.state[0].grip, 0.4);
        r.squeeze(0, false);
        r.step(5);
        const Placement caught = r.hands.placement();
        r.squeeze(0, true);
        r.step(200);
        check(r.difference(caught) < 0.02, std::format("caught: {:.3f} m", r.difference(caught)));
    }

    // One hand lets go, the other holds on: nothing glides away from it.
    {
        Rig r = rig(4.0f);
        r.put(0, r.in_room(r.center) - Vector3d(0.1, 0.0, 0.0));
        r.put(1, r.in_room(r.center) + Vector3d(0.1, 0.0, 0.0));
        r.step();
        r.state[0].squeeze = r.state[1].squeeze = 1.0f;
        r.step(2);
        r.move(0, pose({-0.1, 0.0, 0.0}) * r.state[0].grip, 0.3);
        r.squeeze(0, false);
        const Vector3d held = r.hands.placement().to_scene(SceneHands::palm(r.state[1]));
        r.step(200);
        check((r.in_room(held) - SceneHands::palm(r.state[1])).norm() < 2e-3, "it stays in the other hand");
    }

    // A part glides, too, and slips into its place when it stops near it.
    for (const double away : {0.02, 0.6})
    {
        Rig r;
        r.hands.settings.smoothing = 2.0f;
        r.hands.settings.smooths = SceneHands::Smooths::EveryMovement;
        r.put(0, r.part_in_room(1) + Vector3d(0.0, 0.0, 0.04 + 3.0 * r.hands.placement().scale));
        r.step();
        r.trigger(0, true);
        r.step(30);
        const Vector3d before = r.part_in_room(1);
        r.move(0, pose({0.0, away, 0.0}) * r.state[0].grip, 0.3);
        r.trigger(0, false);
        const double soon = (r.part_in_room(1) - before).norm();
        r.step(300);
        const double later = (r.part_in_room(1) - before).norm();
        const bool back = away < 0.1;
        check(back ? later < 1e-6 && r.hands.parts().empty() : later > soon + 0.05 && std::abs(later - away) < 0.01,
              std::format("a part moved by {} m: {:.3f} m, later {:.3f} m", away, soon, later));
    }
}

void test_inside()
{
    std::cout << "headset: inside of something\n";
    const Cave cave;
    const SceneProbe probe = cave.probe();
    SceneHands hands;
    hands.settings.smoothing = 0.0f;
    std::array<HandState, 2> state;
    state[0].tracked = state[1].tracked = true;
    state[0].grip = state[0].aim = pose({-0.3, 1.2, -0.1});
    state[1].grip = state[1].aim = pose({0.3, 1.2, -0.1});
    const Isometry3d head = pose({0.0, 1.7, 0.0});
    const auto step = [&](int frames) {
        for (int i = 0; i < frames; ++i)
        {
            hands.update(1.0 / 90.0, head, state, probe);
        }
    };
    const auto same = [](const Placement& a, const Placement& b) {
        return (a.position - b.position).norm() < 1e-6 && std::abs(a.scale / b.scale - 1.0) < 1e-6 &&
               a.rotation.angularDistance(b.rotation) < 1e-6;
    };
    hands.place(head, Quaterniond::Identity(), probe);
    step(1);
    const SceneHands start = hands;
    const Placement outside = hands.placement();
    hands.go_inside(head, probe);
    step(90);
    const Placement inside = hands.placement();
    check(cave.space(inside, head) > 1.2 && cave.space(inside, head) < 1.8,
          std::format("in the hollow, {:.2f} m from the wall", cave.space(inside, head)));
    check(inside.rotation.angularDistance(outside.rotation) < 1e-9, "not turned");
    hands.go_inside(head, probe);
    step(90);
    check(same(hands.placement(), inside), "whoever is there already stays");

    // Somebody pulls themselves to a wall.
    const auto to_the_wall = [&] {
        hands.go_inside(head, probe);
        step(90);
        state[0].squeeze = 1.0f;
        step(1);
        for (int i = 0; i < 45; ++i)
        {
            state[0].grip.translation().x() += 0.02;
            state[0].aim = state[0].grip;
            step(1);
        }
    };
    to_the_wall();
    const Placement held = hands.placement();
    check(cave.space(held, head) < 0.8 && cave.space(held, head) > 0.2,
          std::format("the wall is near: {:.2f} m", cave.space(held, head)));
    step(30);
    check(same(hands.placement(), held), "nothing grows while it is held");
    state[0].squeeze = 0.0f;
    double moved = 0.0;
    for (int i = 0; i < 90; ++i)
    {
        step(1);
        const Vector3d here = held.to_scene(head.translation());
        moved = std::max(moved, (hands.placement().to_room(here) - head.translation()).norm());
    }
    check(hands.placement().scale > 1.3 * held.scale,
          std::format("let go, it grows {:.2f} times", hands.placement().scale / held.scale));
    check(moved < 1e-6, std::format("the viewer stays where they are in it: {:.1e} m", moved));
    const Placement grown = hands.placement();
    step(200);
    check(same(hands.placement(), grown), "once");

    hands = start;
    hands.settings.grow_inside = false;
    state[0].grip.translation().x() -= 0.9;
    state[0].aim = state[0].grip;
    step(1);
    to_the_wall();
    const Placement kept = hands.placement();
    state[0].squeeze = 0.0f;
    step(90);
    check(same(hands.placement(), kept), "switched off, it stays as it is");

    // Nothing grows around somebody outside of it; and in a landscape they are put on the ground.
    Rig out;
    out.put(1, out.in_room(out.center));
    out.step();
    out.squeeze(1, true);
    out.move(1, pose({0.1, 1.5, 0.2}), 0.2);
    out.squeeze(1, false);
    const Placement beside = out.hands.placement();
    out.step(90);
    check(out.difference(beside) < 1e-9, "outside nothing grows");
    const Country country(1, hills);
    Rig land(&country);
    land.hands.go_inside(land.head, land.probe());
    land.step(90);
    const Placement& on = land.hands.placement();
    const auto ground =
        land.probe().ray(on.to_scene(land.head.translation()), on.rotation.conjugate() * -Vector3d::UnitY());
    check(std::abs(on.scale * land.radius - 10.0) < 1e-6,
          std::format("a landscape of {:.1f} m", on.scale * land.radius));
    check(ground && std::abs(on.to_room(ground->point).y()) < 0.05, "they stand on it");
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
        const Placement scene = r.hands.placement();
        r.state[0].up_down = true;
        r.secondary(0);
        check(r.hands.parts().contains(1), "up is not back");
        r.state[0].up_down = false;
        const Placement risen = r.hands.placement();
        r.secondary(1);
        check(r.hands.parts().empty() && r.difference(risen) == 0.0 && scene.scale == risen.scale,
              "B: all parts back in their places, and the scene stays where it is");
    }
    {
        // B while a hand holds one: it goes back all the same. And while the scene is on its way: that goes on.
        Rig r;
        const Vector3d home = r.part_in_room(1);
        r.put(1, at_part(r, 1));
        r.step();
        r.trigger(1, true);
        r.move(1, pose({0.6, 1.0, 0.0}), 0.2);
        r.secondary(1);
        r.trigger(1, false);
        check(r.hands.parts().empty() && !r.feedback.click && (r.part_in_room(1) - home).norm() < 1e-9,
              "back out of the hand");
        r.put(1, at_part(r, 1));
        r.step();
        r.trigger(1, true);
        r.move(1, pose({0.6, 1.0, 0.0}), 0.2);
        r.trigger(1, false);
        r.squeeze(0, true);
        r.move(0, pose({-0.6, 1.0, 0.4}), 0.2);
        r.squeeze(0, false);
        const Placement before = r.hands.placement();
        r.state[1].primary = true;
        r.step(2);
        r.state[1].primary = false;
        r.state[1].secondary = true;
        r.step();
        const double jump = r.difference(before);
        r.step(60);
        check(r.hands.parts().empty() && r.hands.untouched() && jump < 0.3 * r.difference(before),
              std::format("A and B one after the other: {:.3f} of {:.3f} m", jump, r.difference(before)));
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
    SceneHands::Settings settings{.smoothing = 0.0f};
    const auto step = [&](int frames = 1) {
        for (int i = 0; i < frames; ++i)
        {
            panel.update(dt, head, hands, occupied, settings);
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
    check((panel.pose().translation() - carried).norm() < 1e-9, "it stays where it was let go");
    const Vector3d beside = heading(head).conjugate() * (carried - head.translation());
    panel.close();
    step();
    head = pose({-2.0, 1.4, 1.0}, Quaterniond(Eigen::AngleAxisd(-2.0, Vector3d::UnitY())));
    panel.show(head);
    check((heading(head).conjugate() * (panel.pose().translation() - head.translation()) - beside).norm() < 1e-6,
          "it comes back where it was put");

    // Like the scene in the same hand
    using Smooths = SceneHands::Smooths;
    hands[1] = {};
    hands[1].tracked = true;
    for (const Smooths smooths : {Smooths::Trembling, Smooths::EveryMovement})
    {
        settings = {.smoothing = 1.5f, .smooths = smooths};
        aim(0.5, 0.5);
        step(30);
        hands[1].squeeze = 1.0f;
        step();
        const Vector3d start = panel.pose().translation(), held = hands[1].grip.translation();
        Isometry3d calm = hands[1].grip;
        SceneHands::Motion motion;
        double most = 0.0, wrong = 0.0;
        for (int i = 0; i < 90; ++i) // it trembles
        {
            hands[1].grip.translation() = held + Vector3d(0.0, 0.002 * std::sin(1.1 * i), 0.0);
            step();
            calm = SceneHands::follow(dt, settings, calm, hands[1].grip, motion);
            most = std::max(most, i < 10 ? 0.0 : (panel.pose().translation() - start).norm());
            wrong = std::max(wrong, (panel.pose().translation() - start - calm.translation() + held).norm());
        }
        check(most < 0.001 && wrong < 1e-9, std::format("it keeps still in a trembling hand: {:.2f} mm", 1e3 * most));
        for (int i = 0; i < 20; ++i)
        {
            hands[1].grip.translation() += Vector3d(0.01, 0.0, 0.0);
            step();
        }
        const auto left = [&] {
            return (hands[1].grip.translation() - held - (panel.pose().translation() - start)).norm();
        };
        const double behind = left();
        hands[1].squeeze = 0.0f;
        step();
        const Vector3d let_go = panel.pose().translation();
        step(120);
        const double after = (panel.pose().translation() - let_go).norm();
        check(smooths == Smooths::EveryMovement ? behind > 0.05 && left() < 1e-3 : behind < 0.03 && after < 1e-9,
              std::format("{:.0f} mm behind the hand, {:.0f} mm after it was let go", 1e3 * behind, 1e3 * after));
    }
    aim(0.5, 0.5);
    hands[1].squeeze = 1.0f;
    step(2);
    hands[1].grip.translation() += Vector3d(0.2, 0.0, 0.0);
    step(2);
    hands[1].squeeze = 0.0f;
    step(2);
    panel.close();
    step();
    panel.show(head);
    const Vector3d opened = panel.pose().translation();
    step(20);
    check((panel.pose().translation() - opened).norm() < 1e-9, "closed on its way, it does not go on");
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
    camera.head = HeadView{.eye = {0.0, 0.0, 4.0}};
    IdLabelRequest flat;
    flat.camera = &camera;
    flat.viewport = {800.0f, 600.0f};
    flat.sources = {&round, 1};
    flat.settings = &settings;
    IdLabelCache cache;
    check(cache.changed(flat) && !cache.changed(flat), "labels are computed once for the same picture");
    camera.head->eye.x() += 0.001;
    check(cache.changed(flat) && !cache.changed(flat), "and again when the head moves");
    round.model(0, 3) += 0.001f;
    check(cache.changed(flat) && !cache.changed(flat), "or a mesh");
}

// A GPU that needs `fixed` ms for a picture, and `pixels` ms more for all of its pixels.
struct SlowGpu
{
    double fixed = 0.0, pixels = 0.0;
    double smoothed = 0.0;

    double picture(double resolution)
    {
        const double ms = fixed + pixels * resolution * resolution;
        smoothed = smoothed == 0.0 ? ms : 0.9 * smoothed + 0.1 * ms;
        return smoothed;
    }
};

void test_pace()
{
    std::cout << "headset: pictures on time\n";
    constexpr double period = 1000.0 / 90.0;
    PicturePace pace;
    SlowGpu gpu;
    float resolution = 1.0f;
    int changes = 0, late = 0;
    double budget = 0.0;
    float most = 1.0f;
    // `too_late`: this picture, by its number
    const auto draw = [&](int pictures, const std::function<bool(int)>& too_late = {}, double window_ms = 0.0) {
        changes = late = 0;
        for (int i = 0; i < pictures; ++i)
        {
            const float before = resolution;
            const bool is_late = too_late && too_late(i);
            late += is_late;
            pace.set_budget(budget, most);
            pace.add(gpu.picture(before), period, is_late, window_ms);
            resolution = pace.next_resolution(before);
            changes += resolution != before ? 1 : 0;
        }
    };
    const auto start = [&](SlowGpu with, float at = 1.0f) {
        pace = {};
        gpu = with;
        resolution = at;
        budget = 0.85;
        most = 1.0f;
    };
    const auto used = [&] { return gpu.smoothed / period; };
    start({.fixed = 1.0, .pixels = 4.0});
    draw(500, {}, 1.0);
    check(resolution == 1.0f, "all pixels while there is time");
    check(pace.window_interval(1) == 1 && pace.window_interval(3) == 3, "the window as often as wanted");
    draw(1, {}, 5.5);
    check(pace.window_interval(1) == 4 && pace.window_interval(6) == 6, "less often if there is no time");

    // It uses what it may, whatever that is.
    for (const double fixed : {0.5, 2.0, 4.0})
    {
        for (const double pixels : {4.0, 9.0, 12.0})
        {
            for (const double share : {0.5, 0.75, 0.85, 1.0})
            {
                start({.fixed = fixed, .pixels = pixels});
                budget = share;
                most = 1.5f;
                draw(600); // 7 s
                const bool at_end = resolution == PicturePace::least || resolution == 1.5f;
                const std::string name = std::format("{} + {} ms, {:.0f} %", fixed, pixels, 100.0 * share);
                check(at_end || (used() < share && used() > 0.9 * share),
                      std::format("{}: {:.0f} % with a resolution of {:.2f}", name, 100.0 * used(), resolution));
                draw(1000);
                check(changes == 0, std::format("{}: then it stays the same ({} changes)", name, changes));
                gpu = {.fixed = 0.5, .pixels = 1.0};
                draw(600);
                check(resolution == 1.5f, std::format("{}: and up: {:.2f}", name, resolution));
            }
        }
    }
    start({.fixed = 1.0, .pixels = 9.0});
    draw(600, {}, 2.0);
    check(gpu.smoothed + 2.0 < 0.85 * period && gpu.smoothed + 2.0 > 0.75 * period && pace.window_interval(1) == 1,
          std::format("the window is part of it: {:.1f} ms", gpu.smoothed));
    budget = 0.6;
    draw(200);
    check(used() < 0.6, "another budget counts at once");
    budget = 0.85;
    draw(300);
    check(used() > 0.76, std::format("and back: {:.0f} %", 100.0 * used()));

    // The headset's software needs some of the time as well: pictures are late if there is not enough for it.
    for (const double other : {0.2, 0.3, 0.45})
    {
        start({.fixed = 1.0, .pixels = 10.0});
        const auto no_room = [&](int i) { return used() > 1.0 - other && i % 5 == 0; };
        draw(2000, no_room);
        const int first = late;
        double sum = 0.0;
        int all = 0;
        for (int i = 0; i < 40; ++i)
        {
            draw(500, no_room);
            sum += used() / 40.0;
            all += late;
        }
        check(sum < 1.0 - other && sum > 0.88 - other,
              std::format("it finds out that {:.0f} % are taken: {:.0f} % are used", 100.0 * other, 100.0 * sum));
        check(first < 60 && all < 120, std::format("{} late pictures, {} of 20000 later on", first, all));
    }
    // The GPU does both at the same time if they do not fit one after the other, and that takes longer. With and
    // without knowing how much the software needs.
    for (const double other : {0.25, 0.4})
    {
        for (const double pixels : {6.0, 12.0})
        {
            for (const bool known : {true, false})
            {
                start({.fixed = 0.8, .pixels = pixels});
                most = 1.5f;
                std::mt19937 random(3);
                // (std::normal_distribution gives other numbers with every standard library)
                const auto noise = [&] {
                    double sum = -6.0;
                    for (int k = 0; k < 12; ++k)
                    {
                        sum += double(random()) / 4294967296.0;
                    }
                    return 1.0 + 0.03 * sum;
                };
                bool crowded = false;
                double busy = 0.0; // the software, as it is measured: every half a second
                double measured = 0.0;
                int too_late = 0, turns = 0;
                float turn = resolution;
                bool up = false;
                constexpr int warm_up = 1500, pictures = 20000;
                double work = 0.0;
                for (int i = 0; i < warm_up + pictures; ++i)
                {
                    const double alone = (gpu.fixed + gpu.pixels * resolution * resolution) * noise() / period;
                    crowded = alone > (crowded ? 0.9 : 1.0) * (1.0 - other);
                    const double share = crowded ? alone + 1.2 * other : alone;
                    gpu.smoothed = 0.9 * gpu.smoothed + 0.1 * share * period;
                    busy += (crowded ? 1.8 : 1.0) * other / 45.0;
                    if (i % 45 == 44)
                    {
                        measured = std::exchange(busy, 0.0);
                    }
                    pace.set_budget(budget, most);
                    pace.set_others(known ? measured : 0.0);
                    pace.add(gpu.smoothed, period, share > 1.0);
                    resolution = pace.next_resolution(resolution);
                    if (i >= warm_up)
                    {
                        too_late += share > 1.0;
                        work += alone / pictures;
                        turn = up ? std::max(turn, resolution) : std::min(turn, resolution);
                        if (up ? resolution < 0.9f * turn : resolution > 1.1f * turn)
                        {
                            up = !up;
                            turn = resolution;
                            ++turns;
                        }
                    }
                }
                const std::string name =
                    std::format("{:.0f} % taken{}, {} ms", 100.0 * other, known ? "" : " (not known)", pixels);
                // (over 200 sequences of random numbers: at most 27 and 440; without looking at this: 435 and 8900)
                check(turns <= 40 && too_late < 600,
                      std::format("{}: calm ({} turns, {} late)", name, turns, too_late));
                check(work > 0.8 * (1.0 - other), std::format("{}: and it is used: {:.0f} %", name, 100.0 * work));
            }
        }
    }
    // Late for another reason: it does not give anything away for long.
    start({.fixed = 0.5, .pixels = 9.0});
    double sum = 0.0;
    for (int i = 0; i < 40; ++i)
    {
        draw(500, [](int k) { return k % 10 == 0; });
        sum += used() / 40.0;
    }
    check(sum > 0.74, std::format("the network is slow: {:.0f} % are used", 100.0 * sum));
    // Late, although the GPU has little to do
    start({.fixed = 0.5, .pixels = 3.0});
    draw(2000, [](int k) { return k % 10 == 0; });
    check(pace.share() == 0.85, "that is not the GPU's fault");

    start({.fixed = 80.0, .pixels = 5.0});
    draw(500);
    check(resolution == PicturePace::least && pace.window_interval(1) == 4, "hopeless: not below the least");
    start({.fixed = 80.0, .pixels = 5.0});
    draw(5);
    check(resolution == 1.0f, "a few slow pictures (the first ones) do not count");

    // from what the user has set
    start({.fixed = 1.0, .pixels = 3.0}, 0.87f);
    draw(100);
    check(resolution == 1.0f, std::format("up at once if there is time: {}", resolution));
    start({.fixed = 1.0, .pixels = 3.0}, 0.4f);
    draw(1500);
    check(resolution == 1.0f, std::format("up from anywhere: {}", resolution));
    start({.fixed = 80.0, .pixels = 5.0}, 0.45f);
    draw(500);
    check(resolution == 0.45f, "never up because the GPU is slow");
    start({.fixed = 1.0, .pixels = 1.0}, 1.3f);
    draw(1);
    check(resolution == 1.0f, "not above the most");
    draw(500);
    resolution = 0.7f;
    draw(45);
    check(resolution == 0.7f, "a new value gets some time first");

    check(PicturePace().window_interval(2) == 2, "nothing is known yet");
    pace = {};
    pace.add(0.0, period);
    check(pace.next_resolution(0.8f) == 0.8f, "no clock: it stays");
}

// The menu as pictures that hang in the room.
void test_panel_view()
{
    std::cout << "headset: the pictures of the menu\n";
    std::array<EyeView, 2> eyes;
    eyes[0].pose = pose({-0.03, 1.6, 0.0});
    eyes[1].pose = pose({0.03, 1.6, 0.0});
    eyes[0].center = {-0.1f, 0.05f};
    eyes[1].center = {0.1f, 0.05f};
    eyes[0].half = eyes[1].half = {1.0f, 1.2f};
    const Eigen::Vector2i pixels(1000, 1200);
    const Eigen::Vector2d size(0.6, 0.5);
    const Quaterniond turn(Eigen::AngleAxisd(0.4, Vector3d(0.2, 1.0, 0.1).normalized()));
    const auto at = [&](double x, double z, const Eigen::Vector2i& before = Eigen::Vector2i::Zero()) {
        return panel_view(pose({x, 1.5, z}, turn), size, eyes, pixels, before);
    };
    const auto seen = at(-0.2, -1.0);
    check(seen.has_value(), "it is in front");
    for (size_t e = 0; seen && e < 2; ++e)
    {
        const EyeView& part = seen->eyes[e];
        check((part.pose.translation() - eyes[e].pose.translation()).norm() < 1e-12, "seen from the eye");
        double outside = 0.0, inside = 0.0;
        for (const Eigen::Vector2d& corner : {Eigen::Vector2d(-0.5, -0.5), Eigen::Vector2d(0.5, -0.5),
                                              Eigen::Vector2d(0.5, 0.5), Eigen::Vector2d(-0.5, 0.5)})
        {
            const auto place = [&](const Eigen::Vector2d& all) -> Eigen::Vector2d { // in the picture: -1..1, y up
                const Vector3d p =
                    part.pose.inverse() * (seen->pose * Vector3d(corner.x() * all.x(), corner.y() * all.y(), 0.0));
                return (p.head<2>() / -p.z() - part.center.cast<double>()).cwiseQuotient(part.half.cast<double>());
            };
            outside = std::max(outside, (place(seen->size) - 2.0 * corner).cwiseAbs().maxCoeff());
            const Eigen::Vector2d in = place(size);
            const Eigen::Vector2d px =
                Eigen::Vector2d(in.x() + 1.0, 1.0 - in.y()).cwiseProduct(0.5 * seen->pixels.cast<double>());
            double nearest = 1e9;
            for (const Eigen::Vector3f& line : seen->outline)
            {
                nearest = std::min(nearest, line.cast<double>().dot(Vector3d(px.x(), px.y(), 1.0)));
            }
            inside = std::max(inside, std::abs(nearest));
        }
        check(outside < 1e-5, std::format("the picture is the rectangle: {}", outside));
        check(inside < 1e-2, std::format("the panel's corners are on the outline: {}", inside));
    }
    check(seen && seen->pixel_scale > 1.3f && seen->pixel_scale < 1.36f && seen->pixels.x() > 350 &&
              seen->pixels.x() < 700,
          std::format("somewhat more pixels than the headset has there: {}", seen ? seen->pixels.x() : 0));
    const auto nearer = at(-0.2, -0.9, seen->pixels), close = at(-0.2, -0.6, seen->pixels);
    check(nearer && nearer->pixels == seen->pixels, "the same pixels after a small step");
    check(close && close->pixels.x() > seen->pixels.x() && close->pixels.x() <= 1000 && close->pixels.y() <= 1200,
          "more if one goes close");
    const auto most = at(0.0, -0.25, seen->pixels);
    check(most && (most->pixels - pixels).maxCoeff() == 0, "at most what the headset recommends");
    check(most && at(0.0, -0.26, Eigen::Vector2i(4000, 3300))->pixels.x() <= 1000, "also after a larger headset");
    check(at(-1.25, -1.0).has_value(), "partly beside the picture, or seen by one eye only");
    check(!at(4.0, -1.0) && !at(0.0, 1.0) && !at(0.0, -0.05), "beside it, behind, or too close");
    check(
        !panel_view(pose({0.0, 1.5, -1.0}, Quaterniond(Eigen::AngleAxisd(3.0, Vector3d::UnitY()))), size, eyes, pixels),
        "nor from behind");
}

void test_picture_rates()
{
    std::cout << "headset: pictures per second\n";
    const auto texts = [](const std::vector<float>& offered) {
        std::string out;
        for (const PictureRate& r : picture_rates(offered))
        {
            out += std::format("{:.0f}{} ", r.drawn(), r.every == 2 ? "*" : "");
        }
        return out;
    };
    check(texts({72.0f, 80.0f, 90.0f, 120.0f}) == "40* 45* 60* 72 80 90 120 ",
          "a Quest 2: " + texts({72, 80, 90, 120}));
    check(texts({60.0f, 72.0f, 80.0f, 120.0f}) == "40* 60* 72 80 120 " &&
              texts({60.0f, 72.0f, 90.0f}) == "45* 72 90 " && texts({60.0f}) == "60 ",
          "never displays with 60 per second, which flicker, if there is anything else");
    check(texts({72.0f}) == "72 " && texts({}).empty() && texts({144.0f, 90.0f}) == "45* 72* 90 144 ", "others");
    const float quest[] = {72.0f, 80.0f, 90.0f, 120.0f};
    check(nearest_rate(quest, 0.0f) == PictureRate{} && nearest_rate({}, 72.0f) == PictureRate{}, "as it likes");
    check(nearest_rate(quest, 40.0f) == PictureRate{80.0f, 2} && nearest_rate(quest, 90.0f) == PictureRate{90.0f, 1} &&
              nearest_rate(quest, 119.0f) == PictureRate{120.0f, 1} && nearest_rate(quest, 1.0f).drawn() == 40.0f,
          "the closest one");

    // The last seconds
    PictureTimes times;
    check(times.late() == 0 && picture_verdict(times, {}).empty(), "nothing yet");
    const auto add = [&](int count, double cpu, double gpu, bool late = false) {
        for (int i = 0; i < count; ++i)
        {
            times.add(
                {.interval_ms = late ? 20.0 : 10.0, .period_ms = 10.0, .cpu_ms = cpu, .gpu_ms = gpu, .late = late});
        }
    };
    const auto blames = [&](const char* what, const RuntimeWork& runtime = {}) {
        return picture_verdict(times, runtime).find(what) != std::string::npos;
    };
    add(500, 1.0, 5.0);
    check(blames("encoder", {.gpu_ms = 3.0, .encoder_ms = 9.8}) &&
              blames("in time", {.gpu_ms = 3.0, .encoder_ms = 8.5}),
          "the encoder, although all are in time");
    check(blames("in time") && times.recent().size() == 500, "all in time");
    add(7, 1.0, 5.0, true);
    check(times.late() == 7 && blames("not because of drawing"), "somebody else");
    check(blames("warps and encodes", {.gpu_ms = 4.5}), "the headset's software");
    add(400, 1.0, 5.0);
    check(times.late() == 7, "still among the last ones");
    add(600, 1.0, 5.0);
    check(times.late() == 0 && times.recent().size() == 1000, "10 seconds later they are forgotten");
    times.clear();
    add(100, 1.0, 5.0);
    add(20, 1.0, 11.0, true);
    check(blames("because of the graphics card:"), "the graphics card");
    times.clear();
    add(300, 1.0, 5.0);
    add(1, 1.0, 5.0, true);
    add(1, 1.0, 5.0);
    add(1, 1.0, 14.0); // (known later)
    add(300, 1.0, 5.0);
    check(blames("because of the graphics card:"), "even if it was only once");
    times.clear();
    add(100, 9.5, 3.0);
    add(3, 9.5, 3.0, true);
    check(blames("processor"), "the processor");
}

void test_gpu_load()
{
    std::cout << "what other programs do with the graphics card\n";
    const GpuClient client = parse_gpu_client("pos:\t0\ndrm-driver:\tamdgpu\ndrm-client-id:\t26\n"
                                              "drm-pdev:\t0000:07:00.0\ndrm-engine-gfx:\t1000 ns\n"
                                              "drm-engine-capacity-gfx:\t2\ndrm-engine-compute:\t30 ns\n"
                                              "drm-engine-enc:\t500 ns\ndrm-engine-dec:\t7 ns\n");
    check(client.id == "26 0000:07:00.0 " && client.drawing_ns == 1030 && client.video_ns == 507, "amdgpu");
    check(parse_gpu_client("pos:\t0\nflags:\t02\n").id.empty() && parse_gpu_client("").id.empty(), "another file");
    const GpuLoadOfOthers nobody({"no such program"});
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    check(nobody.load().drawing == 0.0 && nobody.load().video == 0.0, "nobody");
}

void test_settings()
{
    std::cout << "headset: settings\n";
    HeadsetSettings s;
    s.hands = {.size = 1.25f,
               .keep_level = true,
               .turn_step = 45.0f,
               .speed = 0.5f,
               .swap_sticks = true,
               .smoothing = 7.5f,
               .smooths = SceneHands::Smooths::EveryMovement,
               .grow_inside = false};
    s.comfort = Comfort::Strong;
    s.hints = Hints::Never;
    s.label_pointed = false;
    s.resolution = 0.8f;
    s.auto_resolution = false;
    s.msaa_samples = 2;
    s.calm_lines = CalmLines::Filter;
    s.picture_rate = 45.0f;
    s.sharpness = 0.25f;
    s.outer_saving = 0.85f;
    s.gpu_budget = 0.65f;
    s.floor = false;
    s.monitor = MonitorView::Off;
    s.steady = false;
    s.field_of_view = 80.0f;
    s.monitor_interval = 3;
    s.mesh_folder = "/home/somebody/my = meshes/\xc3\xa4";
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
    test_huge_scene();
    test_whole_scene();
    test_from_afar();
    test_level();
    test_sticks();
    test_pressed_stick();
    test_turning_center();
    test_smoothing();
    test_soft_movements();
    test_inside();
    test_parts();
    test_clicks();
    test_panel();
    test_probe();
    test_labels();
    test_pace();
    test_panel_view();
    test_picture_rates();
    test_gpu_load();
    test_settings();
}

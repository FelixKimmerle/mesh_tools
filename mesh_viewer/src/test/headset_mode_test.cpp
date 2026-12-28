#include "headset_mode_test.hpp"

#include "app/application.hpp"
#include "app/headset_mode.hpp"
#include "check.hpp"
#include "fake_headset.hpp"
#include "immersive/headset/headset_connection.hpp"
#include "ui/imgui_layer.hpp"
#include "vulkan/context.hpp"
#include "vulkan/image.hpp"
#include "vulkan/image_frame.hpp"

#include "core/generators/surface_generators.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <functional>
#include <iostream>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>

namespace proc = mesh_tools::proc;
using namespace mesh_tools::viewer;
using namespace mesh_tools::viewer::headset;
using Eigen::Isometry3d;
using Eigen::Quaterniond;
using Eigen::Vector3d;
using State = HeadsetSession::State;
using namespace std::chrono_literals;

namespace
{

bool contains(const std::string& text, const std::string& part)
{
    return text.find(part) != std::string::npos;
}

// Until `done`, or for 5 seconds.
bool wait_for(const std::function<bool()>& done)
{
    const auto end = std::chrono::steady_clock::now() + 5s;
    while (!done())
    {
        if (std::chrono::steady_clock::now() > end)
        {
            return false;
        }
        std::this_thread::sleep_for(1ms);
    }
    return true;
}

// Everything given back, and nothing done that OpenXR does not allow.
void check_clean(const std::string& when)
{
    FakeHeadset& fake = fake_headset();
    check(fake.open_objects() == 0, std::format("{}: {} OpenXR objects left", when, fake.open_objects()));
    for (const std::string& complaint : fake.complaints)
    {
        check(false, std::format("{}: {}", when, complaint));
    }
    fake.reset();
}

Isometry3d looking(const Vector3d& from, const Vector3d& to)
{
    Isometry3d pose = Isometry3d::Identity();
    pose.linear() = Quaterniond::FromTwoVectors(-Vector3d::UnitZ(), to - from).toRotationMatrix();
    pose.translation() = from;
    return pose;
}

bool same_pose(const Isometry3d& a, const Isometry3d& b)
{
    return (a.matrix() - b.matrix()).cwiseAbs().maxCoeff() < 1e-5;
}

// Part of the picture that is not of the color of its corner.
double drawn(const RgbaImage& image)
{
    size_t different = 0;
    for (size_t p = 0; p < image.rgba.size(); p += 4)
    {
        const auto off = [&](size_t c) { return std::abs(int(image.rgba[p + c]) - int(image.rgba[c])); };
        different += off(0) + off(1) + off(2) > 12 ? 1 : 0;
    }
    return image.rgba.empty() ? 0.0 : double(different) / double(image.rgba.size() / 4);
}

// =============================================================================
// HeadsetSession
// =============================================================================

// Two images in one color each, as the renderer leaves them.
struct ColoredEyes
{
    ColoredEyes(const VulkanContext& context, const HeadsetInfo& info) : ctx(context)
    {
        for (Image& image : images)
        {
            image = Image(ctx, {.width = info.eye_width,
                                .height = info.eye_height,
                                .usage = VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT |
                                         VK_IMAGE_USAGE_SAMPLED_BIT});
        }
    }
    void record(VkCommandBuffer cb) const
    {
        for (size_t i = 0; i < 2; ++i)
        {
            VkImageMemoryBarrier b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
            b.image = images[i].handle();
            b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
            b.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
            b.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
            vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr,
                                 0, nullptr, 1, &b);
            const VkClearColorValue color{{i == 0 ? 1.0f : 0.0f, i == 0 ? 0.0f : 1.0f, 0.2f, 1.0f}};
            vkCmdClearColorImage(cb, b.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &color, 1, &b.subresourceRange);
            b.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
            b.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
            b.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
            b.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
            // (where HeadsetSession expects the end of a render pass)
            vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_TRANSFER_BIT,
                                 VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                                 0, 0, nullptr, 0, nullptr, 1, &b);
        }
    }
    std::array<VkImage, 2> handles() const
    {
        return {images[0].handle(), images[1].handle()};
    }
    ~ColoredEyes()
    {
        ctx.wait_idle(); // the last frames use them
    }
    ColoredEyes(const ColoredEyes&) = delete;
    ColoredEyes& operator=(const ColoredEyes&) = delete;

    const VulkanContext& ctx;
    std::array<Image, 2> images;
};

bool is_color(const RgbaImage& image, uint32_t width, uint32_t height, const std::array<int, 3>& rgb)
{
    bool same = image.width == width && image.height == height && !image.rgba.empty();
    for (size_t p = 0; p < image.rgba.size(); ++p)
    {
        same = same && (p % 4 == 3 || std::abs(int(image.rgba[p]) - rgb[p % 4]) <= 1);
    }
    return same;
}

void test_session(const VulkanContext& ctx)
{
    std::cout << "headset: a session, its pictures and hands\n";
    FakeHeadset& fake = fake_headset();
    fake.reset();
    {
        HeadsetSession session(ctx, HeadsetRuntime::find(), 1.0f);
        check(session.info().headset == "Test headset" && session.info().runtime == "Pretended 1.2.3",
              "names of headset and runtime: " + session.info().headset + ", " + session.info().runtime);
        check(session.info().eye_width == 256 && session.info().eye_height == 272, "the size that is recommended");
        check(!session.running() && !session.begin_frame(), "no pictures before it is worn");
        check(session.poll() == State::Active && session.running(), "put on: it wants pictures");

        fake.head = looking({0.2, 1.7, 0.1}, {0.0, 1.0, -2.0});
        fake.hands[0] = {.tracked = true,
                         .grip = FakeHeadset::at(-0.3, 1.1, -0.3),
                         .aim = looking({-0.3, 1.15, -0.35}, {0.0, 1.0, -2.0}),
                         .squeeze = 0.25f,
                         .trigger = 0.5f,
                         .stick = {0.1f, -0.2f},
                         .primary = true,
                         .menu = true};
        fake.hands[1] = {.tracked = true,
                         .grip = FakeHeadset::at(0.3, 1.2, -0.3),
                         .aim = looking({0.3, 1.25, -0.35}, {0.0, 0.0, -2.0}),
                         .squeeze = 0.75f,
                         .trigger = 1.0f,
                         .stick = {-0.3f, 0.4f},
                         .secondary = true};
        std::optional<HeadsetFrame> frame = session.begin_frame();
        check(frame && frame->valid && frame->draw, "a frame to draw");
        check(same_pose(frame->head, fake.head), "where the head is");
        const Vector3d between = frame->eyes[1].pose.translation() - frame->eyes[0].pose.translation();
        check(std::abs(between.norm() - 0.064) < 1e-5 && between.dot(fake.head.linear().col(0)) > 0.0,
              "the right eye is right of the left one");
        const float left = std::tan(-0.9f), right = std::tan(0.7f);
        check(std::abs(frame->eyes[0].center.x() - 0.5f * (left + right)) < 1e-5f &&
                  std::abs(frame->eyes[0].half.x() - 0.5f * (right - left)) < 1e-5f &&
                  std::abs(frame->eyes[0].center.x() + frame->eyes[1].center.x()) < 1e-5f,
              "how far the eyes see to each side");
        for (size_t i = 0; i < 2; ++i)
        {
            const HandState &got = frame->hands[i], &set = fake.hands[i];
            const std::string hand = i == 0 ? "left hand: " : "right hand: ";
            check(got.tracked && same_pose(got.grip, set.grip) && same_pose(got.aim, set.aim), hand + "poses");
            check(got.squeeze == set.squeeze && got.trigger == set.trigger, hand + "grip and trigger");
            check(got.stick == set.stick, hand + "stick");
            check(got.primary == set.primary && got.secondary == set.secondary && got.menu == set.menu,
                  hand + "buttons");
            check(got.up_down, hand + "a controller with two buttons above each other");
        }

        ColoredEyes eyes(ctx, session.info());
        session.end_frame(*frame, eyes.handles(), [&](VkCommandBuffer cb) { eyes.record(cb); });
        check(fake.frames == 1 && fake.pictures == 1, "one picture was shown");
        check(is_color(fake.picture(ctx, 0), 256, 272, {255, 0, 51}), "the left eye gets the left picture");
        check(is_color(fake.picture(ctx, 1), 256, 272, {0, 255, 51}), "the right eye gets the right picture");
        frame = session.begin_frame();
        check(frame && std::abs(frame->dt - 1.0 / 72.0) < 1e-4 && std::abs(frame->period - 1.0 / 72.0) < 1e-4,
              "72 pictures per second");
        session.end_frame(*frame, eyes.handles(), [&](VkCommandBuffer cb) { eyes.record(cb); });

        session.vibrate(1, 0.6f, 0.03f);
        check(fake.vibration[0] == 0.0f && fake.vibration[1] == 0.6f, "vibration of the right hand");

        const size_t objects = fake.open_objects();
        session.set_resolution(0.5f);
        check(session.info().eye_width == 128 && session.info().eye_height == 136 && fake.open_objects() == objects,
              "smaller pictures in place of the others");
        const ColoredEyes small(ctx, session.info());
        frame = session.begin_frame();
        session.end_frame(*frame, small.handles(), [&](VkCommandBuffer cb) { small.record(cb); });
        check(is_color(fake.picture(ctx, 1), 128, 136, {0, 255, 51}), "a smaller picture");

        fake.change_state(XR_SESSION_STATE_VISIBLE);
        check(session.poll() == State::Visible, "the headset's own menu is open");
        frame = session.begin_frame();
        check(frame && frame->valid && !frame->hands[0].tracked && !frame->hands[1].tracked,
              "the hands belong to that menu");
        session.end_frame(*frame, small.handles(), [&](VkCommandBuffer cb) { small.record(cb); });

        fake.sees_room = false;
        const int before = fake.pictures;
        frame = session.begin_frame();
        check(frame && !frame->valid, "it does not know where it is");
        session.end_frame(*frame, small.handles(), [&](VkCommandBuffer) { check(false, "nothing to draw then"); });
        check(fake.pictures == before, "a frame without a picture");
        fake.sees_room = true;

        fake.change_state(XR_SESSION_STATE_STOPPING);
        fake.change_state(XR_SESSION_STATE_IDLE);
        check(session.poll() == State::Idle && !session.running() && !session.begin_frame(), "taken off");
        fake.change_state(XR_SESSION_STATE_READY);
        check(session.poll() == State::Active && session.begin_frame().has_value(), "and put on again");
    }
    check_clean("after a session");

    fake.knows_floor = false;
    {
        HeadsetSession session(ctx, HeadsetRuntime::find(), 1.0f);
        session.poll();
        const std::optional<HeadsetFrame> frame = session.begin_frame();
        check(frame && std::abs(frame->head.translation().y() - 1.3) < 1e-5,
              "a runtime that does not know the floor: eyes 1.3 m above it");
    }
    check_clean("without a floor");
}

void test_unavailable(const VulkanContext& ctx)
{
    std::cout << "headset: why there is none\n";
    FakeHeadset& fake = fake_headset();
    using Reason = HeadsetUnavailable::Reason;
    const auto expect = [&](Reason reason, const std::string& text) {
        try
        {
            HeadsetSession session(ctx, HeadsetRuntime::find(), 1.0f);
            check(false, "no headset expected: " + text);
        }
        catch (const HeadsetUnavailable& e)
        {
            check(e.reason == reason && contains(e.what(), text), std::format("\"{}\" says \"{}\"", e.what(), text));
        }
        check_clean(text);
    };
    fake.reset();
    fake.installed = false;
    expect(Reason::NoRuntime, "No OpenXR runtime is active");
    fake.fail("xrCreateInstance", XR_ERROR_RUNTIME_FAILURE);
    expect(Reason::NoRuntime, "does not answer");
    fake.connected = false;
    expect(Reason::NoHeadset, "Pretended 1.2.3 is there, but sees no headset (XR_ERROR_FORM_FACTOR_UNAVAILABLE)");
    fake.vulkan = false;
    expect(Reason::Unsuitable, "does not support Vulkan");
    fake.least_vulkan_minor = 9;
    expect(Reason::Unsuitable, "needs Vulkan 1.9");
    fake.srgb = false;
    expect(Reason::Unsuitable, "does not take sRGB images");

    uint32_t count = 0;
    vkEnumeratePhysicalDevices(ctx.instance(), &count, nullptr);
    std::vector<VkPhysicalDevice> devices(count);
    vkEnumeratePhysicalDevices(ctx.instance(), &count, devices.data());
    const std::string ours = fake.gpu;
    for (const VkPhysicalDevice device : devices)
    {
        VkPhysicalDeviceProperties other{};
        vkGetPhysicalDeviceProperties(device, &other);
        if (ours != other.deviceName)
        {
            fake.gpu = other.deviceName;
            expect(Reason::Unsuitable, std::format("Start it with --device \"{}\"", other.deviceName));
            fake.gpu = ours;
        }
    }
}

// =============================================================================
// HeadsetConnection
// =============================================================================

void test_connection(const VulkanContext& ctx)
{
    std::cout << "headset: comes and goes\n";
    FakeHeadset& fake = fake_headset();
    fake.reset();
    using Change = HeadsetConnection::Change;
    {
        HeadsetConnection c(ctx, 5ms);
        const auto wait_until = [&](Change wanted) { return wait_for([&] { return c.update(1.0f) == wanted; }); };
        check(c.update(1.0f) == Change::None && !c.session() && fake.sessions == 0, "off: it looks for nothing");

        fake.installed = false;
        c.set_wanted(true);
        check(wait_until(Change::Problem) && contains(c.problem(), "No OpenXR runtime") && c.wanted(),
              "no runtime: " + c.problem());
        fake.connected = false;
        fake.installed = true;
        check(wait_until(Change::Problem) && contains(c.problem(), "sees no headset") && c.wanted(),
              "a runtime without a headset: " + c.problem());
        fake.connected = true;
        check(wait_until(Change::Connected) && c.session() && c.problem().empty(), "it is there");
        check(c.update(1.0f) == Change::State && c.state() == State::Active && c.update(1.0f) == Change::None, "worn");

        fake.lose_instance();
        check(c.update(1.0f) == Change::Disconnected && !c.session() && c.wanted() &&
                  c.problem() == "The connection to the headset was lost.",
              "gone: " + c.problem());
        check(wait_until(Change::Connected) && fake.sessions == 2, "and back again");
        fake.fail("xrPollEvent", XR_ERROR_SESSION_LOST);
        check(c.update(1.0f) == Change::Disconnected && c.wanted() &&
                  contains(c.problem(), "was lost (xrPollEvent: XR_ERROR_SESSION_LOST)"),
              "gone in the middle of it: " + c.problem());
        fake.fail("xrCreateSession", XR_ERROR_RUNTIME_FAILURE);
        check(wait_until(Change::Problem) && c.wanted() &&
                  c.problem() == "VR could not start: xrCreateSession: XR_ERROR_RUNTIME_FAILURE",
              "does not start: " + c.problem());
        check(wait_until(Change::Connected) && c.update(1.0f) == Change::State, "starts the next time");

        fake.change_state(XR_SESSION_STATE_STOPPING);
        fake.change_state(XR_SESSION_STATE_IDLE);
        fake.change_state(XR_SESSION_STATE_EXITING);
        check(c.update(1.0f) == Change::Disconnected && !c.wanted() && !c.session() && c.problem().empty(),
              "closed in the headset: off");

        // An error that comes back every time must not go on forever.
        c.set_wanted(true);
        for (int i = 1; i <= 3; ++i)
        {
            check(wait_until(Change::Connected), std::format("connected, {}", i));
            c.failed(std::runtime_error("out of paint"));
            check(!c.session() && contains(c.problem(), "out of paint"), "the reason: " + c.problem());
            check(c.wanted() == (i < 3), std::format("after {} errors: {}", i, c.wanted() ? "on" : "off"));
        }
        check(c.problem() == "VR was switched off after 3 errors: out of paint", "why it is off: " + c.problem());
        c.set_wanted(true);
        check(c.problem().empty() && wait_until(Change::Connected), "switched on again");
        c.set_wanted(false);
        check(c.update(1.0f) == Change::Disconnected && !c.session(), "switched off");

        fake.vulkan = false;
        c.set_wanted(true);
        check(wait_until(Change::Problem) && !c.wanted() && contains(c.problem(), "does not support Vulkan"),
              "cannot work here: off, " + c.problem());
        fake.vulkan = true;
        c.set_wanted(true);
        check(wait_until(Change::Connected), "on");
    }
    check_clean("after the connection");
}

// =============================================================================
// HeadsetMode
// =============================================================================

void test_mode(const VulkanContext& ctx)
{
    std::cout << "headset: a scene to walk around in\n";
    FakeHeadset& fake = fake_headset();
    fake.reset();
    ImageFrame window(ctx);
    const ImGuiLayer ui(ctx, window.render_pass());
    Scene scene(ctx);
    View view;
    Selection selection;
    const ObjectId sphere = scene.add_mesh("sphere", proc::gen::uv_sphere(48, 24)).id;
    View* views[] = {&view};
    {
        HeadsetMode mode(ctx, scene, selection, 5ms);
        mode.settings.msaa_samples = 1;
        mode.settings.hints = Hints::Never;
        mode.settings.floor = false;
        const auto draw = [&](int frames) {
            HeadsetMode::Done all;
            for (int i = 0; i < frames; ++i)
            {
                mode.update();
                scene.sync_views(views);
                all.selected |= mode.frame(view).selected;
            }
            return all;
        };
        const auto connect = [&] {
            return wait_for([&] {
                mode.update();
                return mode.running();
            });
        };
        const auto problem = [&] { return mode.status().problem; };
        check(!mode.enabled() && !mode.update() && mode.caption().empty() && mode.settled(), "off at first");
        mode.set_enabled(true);
        check(mode.panel_open && contains(mode.caption(), "waiting"), "on: the panel says how it is");
        check(connect(), "connected: " + problem());
        fake.hands[0].tracked = fake.hands[1].tracked = true;
        fake.hands[0].grip = fake.hands[0].aim = FakeHeadset::at(-0.3, 1.0, 0.3);
        fake.hands[1].grip = fake.hands[1].aim = FakeHeadset::at(0.3, 1.0, 0.3);
        draw(3);
        HeadsetStatus status = mode.status();
        check(status.connected && status.worn && status.problem.empty() && fake.pictures == 3, "three pictures");
        check(std::abs(status.scene_size - 0.7) < 0.01, std::format("the scene is {:.2f} m large", status.scene_size));
        const RgbaImage left = fake.picture(ctx, 0), right = fake.picture(ctx, 1);
        check(left.width == 256 && left.height == 272, "size of the pictures");
        check(drawn(left) > 0.05 && drawn(right) > 0.05,
              std::format("the sphere is seen by both eyes ({:.2f}, {:.2f})", drawn(left), drawn(right)));
        check(left.rgba != right.rgba, "from two sides");

        const auto center = [&] { return mode.hands().placement().to_room(Vector3d::Zero()); };
        check(center().z() < -0.5 && std::abs(center().x()) < 0.01, "it is in front of the viewer");

        // a click with the right hand
        fake.hands[1].aim = looking({0.3, 1.2, -0.1}, center());
        fake.hands[1].grip = FakeHeadset::at(0.3, 1.2, -0.1);
        check(!draw(3).selected && mode.hands().looks()[1].hit.has_value(), "the right hand points at the sphere");
        fake.hands[1].trigger = 1.0f;
        draw(3);
        fake.hands[1].trigger = 0.0f;
        const bool selected = draw(3).selected;
        check(selected && selection.items == std::vector{SelectionItem::make_object(sphere)}, "a click selects it");

        // held with the left hand, and moved
        fake.hands[0].aim = looking({-0.3, 1.2, -0.1}, center());
        fake.hands[0].grip = FakeHeadset::at(-0.3, 1.2, -0.1);
        draw(3);
        fake.hands[0].squeeze = 1.0f;
        draw(3);
        const Vector3d before = center();
        for (int i = 0; i < 20; ++i)
        {
            fake.hands[0].aim.translation().y() += 0.01;
            fake.hands[0].grip.translation().y() += 0.01;
            draw(1);
        }
        check(mode.status().hands[0] == SceneHands::Activity::Holding && center().y() > before.y() + 0.1,
              std::format("it follows the hand: {:.2f} m up", center().y() - before.y()));
        check(fake.vibration[0] > 0.0f, "which feels that it has it");
        check(fake.picture(ctx, 0).rgba != left.rgba, "and looks different now");
        fake.hands[0].squeeze = 0.0f;
        draw(3);

        // ID labels on the element pointed at: the lines of its magnified copy are not hidden by the sphere
        view.settings.labels.nodes = view.settings.labels.faces = true;
        fake.hands[1].aim = looking({0.3, 1.2, -0.1}, center());
        draw(3);
        {
            std::vector<MarkItem> hidden;
            const RoomItems room = mode.add_room(view, hidden);
            check(room.overlays.empty(), "the monitor's usual view has its own labels");
            view.camera.head = HeadView{};
            RoomItems with = mode.add_room(view, hidden);
            view.camera.head.reset();
            check(!with.overlays.empty() && with.pictures.size() >= 3,
                  std::format("a copy with {} labels", with.pictures.size()));

            ViewportRenderer renderer(ctx, VK_SAMPLE_COUNT_1_BIT);
            renderer.resize(200, 200);
            const ViewDrawLists lists = scene.draw_lists(view, {});
            const auto picture = [&](std::span<const MarkItem> lines, const RoomItems& over) {
                ctx.immediate_submit([&](VkCommandBuffer cb) {
                    renderer.record(cb, view.camera.frustum(1.0f), lists.items, {}, {}, view.settings, lines, over);
                });
                return read_image(ctx, renderer.image(), 200, 200, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL).rgba;
            };
            // a line through the middle of the sphere
            Buffer through(ctx, 2 * sizeof(WireVertex), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT,
                           VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
            std::vector<WireVertex> ends;
            add_line(ends, Eigen::Vector3f(-0.3f, 0.0f, 0.0f), Eigen::Vector3f(0.3f, 0.1f, 0.1f));
            through.write(ends.data(), ends.size() * sizeof(WireVertex));
            MarkItem line;
            line.vertices = &through;
            line.count = 2;
            line.edges = line.smooth = true;
            line.size = 3.0f;
            RoomItems over;
            over.overlays.push_back(line);
            const auto plain = picture({}, {});
            check(picture({&line, 1}, {}) == plain, "the sphere hides a line inside of it");
            check(picture({}, over) != plain, "but not one that is drawn over the scene");
            ctx.wait_idle();
        }
        view.settings.labels.nodes = view.settings.labels.faces = false;
        draw(2);

        // the menu
        std::vector<MarkItem> marks;
        check(mode.add_room(view, marks).pictures.empty(), "no menu yet");
        fake.hands[0].menu = true;
        draw(2);
        fake.hands[0].menu = false;
        draw(2);
        check(mode.add_room(view, marks).pictures.size() == 1, "the menu button opens the menu");

        // the window
        const Eigen::Vector3f target = view.camera.target;
        const float distance = view.camera.distance;
        mode.settings.monitor = MonitorView::RightEye;
        mode.update_cameras(0.01f, {&view});
        check(view.camera.head.has_value() && !mode.shows_pictures(), "the monitor shows what the right eye sees");
        mode.settings.monitor = MonitorView::Scene;
        mode.update_cameras(0.01f, {&view});
        check(!view.camera.head && view.camera.distance != distance && mode.add_room(view, marks).props.size() > 4,
              "a spectator sees the person");
        mode.settings.monitor = MonitorView::BothEyes;
        mode.update_cameras(0.01f, {&view});
        check(view.camera.target == target && view.camera.distance == distance, "then the camera is the user's again");
        check(mode.shows_pictures() && mode.pictures()[0] && mode.pictures()[1], "both pictures");

        mode.settings.msaa_samples = 4;
        draw(2);
        check(problem().empty() && drawn(fake.picture(ctx, 0)) > 0.05, "with smooth edges: " + problem());

        // what goes wrong
        const int pictures = fake.pictures;
        fake.fail("xrEndFrame", XR_ERROR_RUNTIME_FAILURE);
        draw(1);
        check(!mode.status().connected && mode.enabled() &&
                  problem() == "VR stopped because of an error: xrEndFrame: XR_ERROR_RUNTIME_FAILURE",
              "an error is shown as it is: " + problem());
        mode.update_cameras(0.01f, {&view});
        check(!mode.shows_pictures() && !view.camera.also_visible && mode.add_room(view, marks).props.empty(),
              "nobody in the scene then");
        check(connect() && fake.pictures == pictures, "it comes back by itself");
        draw(3);
        check(fake.pictures > pictures && problem().empty(), "and goes on");
        fake.fail("xrWaitFrame", XR_ERROR_INSTANCE_LOST);
        draw(1);
        check(contains(problem(), "The connection to the headset was lost") && mode.enabled(), "lost: " + problem());
        check(connect(), "connected again");
        draw(2);

        scene.clear();
        selection.clear();
        draw(2);
        check(problem().empty() && mode.running(), "an empty scene");

        mode.set_enabled(false);
        check(mode.update() && !mode.status().connected && mode.caption().empty(), "off");
        check(fake.open_objects() == 0, "nothing is left of it");
        mode.set_enabled(true);
        check(connect(), "on again");
        draw(2);
    }
    check_clean("after the end");
}

} // namespace

void test_headset_mode(const VulkanContext& ctx)
{
    fake_headset().gpu = ctx.properties().deviceName;
    test_session(ctx);
    test_unavailable(ctx);
    test_connection(ctx);
    test_mode(ctx);
}

void test_headset_application(const std::filesystem::path& out_dir)
{
    std::cout << "headset: the application with it\n";
    namespace fs = std::filesystem;
    FakeHeadset& fake = fake_headset();
    fake.reset();
    {
        const VulkanContext ctx({}); // the application will take the same one
        fake.gpu = ctx.properties().deviceName;
    }
    fake.hands[0].tracked = fake.hands[1].tracked = true;
    fake.hands[0].grip = fake.hands[0].aim = FakeHeadset::at(-0.3, 1.1, -0.2);
    fake.hands[1].grip = fake.hands[1].aim = FakeHeadset::at(0.3, 1.1, -0.2);
    // (several of these tests may run at the same time)
    const fs::path own = fs::temp_directory_path() / std::format("mesh_viewer_test_{:08x}", std::random_device{}());
    const fs::path dir = out_dir.empty() ? own : out_dir;
    fs::create_directories(dir);
    for (const MonitorView monitor : {MonitorView::BothEyes, MonitorView::Scene})
    {
        const std::string name = monitor == MonitorView::Scene ? "vr_spectator" : "vr_both";
        const fs::path files[] = {dir / (name + ".png"), dir / (name + "_left_eye.png"),
                                  dir / (name + "_right_eye.png")};
        for (const fs::path& file : files)
        {
            fs::remove(file);
        }
        ApplicationConfig config;
        config.window.headless = config.offscreen = true;
        config.window.width = 640;
        config.window.height = 400;
        config.startup_sphere = true;
        config.log_file = false;
        config.headset = true;
        config.monitor_view = monitor;
        config.screenshot = files[0];
        {
            Application application(config);
            check(application.run() == 0, name + ": it ends without an error");
        }
        check(fake.pictures >= 30, std::format("{}: {} pictures in the headset", name, fake.pictures));
        for (const fs::path& file : files)
        {
            check(fs::exists(file) && fs::file_size(file) > 1000, "a picture: " + file.filename().string());
        }
        const auto hands = fake.hands;
        check_clean(name);
        fake.hands = hands;
    }
    if (out_dir.empty())
    {
        fs::remove_all(dir);
    }
    fake.reset();
}

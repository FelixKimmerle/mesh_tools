#include "headset_mode_test.hpp"

#include "app/application.hpp"
#include "app/headset_mode.hpp"
#include "app/headset_props.hpp"
#include "check.hpp"
#include "fake_headset.hpp"
#include "immersive/headset/headset_connection.hpp"
#include "offscreen/offscreen_renderer.hpp"
#include "render/gpu_glyphs.hpp"
#include "tracking/image.hpp"
#include "ui/imgui_layer.hpp"
#include "vulkan/context.hpp"
#include "vulkan/image.hpp"
#include "vulkan/image_frame.hpp"
#include "vulkan/vk_check.hpp"

#include "core/generators/surface_generators.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <iostream>
#include <iterator>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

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

// Pixels of a picture for colored glasses that only one eye sees: beside the things that the two eyes see at different
// places. Red without green or the other way round, which both kinds of glasses tell apart. (Not much of it: a slow
// computer draws with fewer pixels, which makes them pale.)
struct ColorFringes
{
    size_t red = 0;
    size_t green = 0;
};

ColorFringes color_fringes(const std::filesystem::path& file)
{
    std::ifstream in(file, std::ios::binary);
    const std::string data{std::istreambuf_iterator<char>(in), {}};
    tracking::Image image;
    ColorFringes found;
    if (!tracking::decode_image({reinterpret_cast<const uint8_t*>(data.data()), data.size()}, image))
    {
        return found;
    }
    for (int y = 0; y < image.height; ++y)
    {
        for (int x = 0; x < image.width; ++x)
        {
            const uint8_t* rgb = image.pixel(x, y);
            found.red += rgb[0] > rgb[1] + 20;
            found.green += rgb[1] > rgb[0] + 20;
        }
    }
    return found;
}

Isometry3d looking(const Vector3d& from, const Vector3d& to)
{
    Isometry3d pose = Isometry3d::Identity();
    pose.linear() = Quaterniond::FromTwoVectors(-Vector3d::UnitZ(), to - from).toRotationMatrix();
    pose.translation() = from;
    return pose;
}

// Lays `over` onto `below` like a headset's software does it with a rectangle in the room. How far that is from
// `wanted` where the rectangle is, and how far `below` alone (mean of the colors, 0..255).
std::pair<double, double> differences(const RgbaImage& wanted, const RgbaImage& below, const RgbaImage& over,
                                      const FakeHeadset::Quad& quad, const EyeView& eye)
{
    const auto to_light = [](double v) { return v <= 0.04045 ? v / 12.92 : std::pow((v + 0.055) / 1.055, 2.4); };
    const auto to_value = [](double v) { return v <= 0.0031308 ? v * 12.92 : 1.055 * std::pow(v, 1 / 2.4) - 0.055; };
    const Isometry3d to_quad = quad.pose.inverse() * eye.pose;
    const Vector3d from = to_quad.translation();
    double with = 0.0, without = 0.0;
    size_t count = 0;
    for (uint32_t y = 0; y < below.height; ++y)
    {
        for (uint32_t x = 0; x < below.width; ++x)
        {
            std::array<double, 4> sum{}; // of 5x5 places in the pixel
            bool inside = true;
            for (int k = 0; k < 25 && inside; ++k)
            {
                const double px = (x + (k % 5 + 0.5) / 5) / below.width, py = (y + (k / 5 + 0.5) / 5) / below.height;
                const Vector3d ray = to_quad.linear() * Vector3d(eye.center.x() + (2 * px - 1) * eye.half.x(),
                                                                 eye.center.y() + (1 - 2 * py) * eye.half.y(), -1.0);
                const Vector3d at = from - ray * (from.z() / ray.z());
                const double u = at.x() / quad.size.x() + 0.5, v = 0.5 - at.y() / quad.size.y();
                inside = ray.z() < 0.0 && u > 0.0 && u < 1.0 && v > 0.0 && v < 1.0;
                if (inside)
                {
                    const size_t p = 4 * (size_t(v * over.height) * over.width + size_t(u * over.width));
                    for (size_t c = 0; c < 4; ++c)
                    {
                        const double value = over.rgba[p + c] / 255.0;
                        sum[c] += (c < 3 ? to_light(value) : value) / 25;
                    }
                }
            }
            if (!inside)
            {
                continue;
            }
            for (size_t c = 0; c < 3; ++c)
            {
                const size_t p = 4 * (size_t(y) * below.width + x) + c;
                const double both = to_value(sum[c] + (1.0 - sum[3]) * to_light(below.rgba[p] / 255.0)) * 255.0;
                with += std::abs(both - wanted.rgba[p]);
                without += std::abs(double(below.rgba[p]) - wanted.rgba[p]);
                ++count;
            }
        }
    }
    return {with / double(std::max<size_t>(count, 1)), without / double(std::max<size_t>(count, 1))};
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
class ColoredEyes
{
  public:
    ColoredEyes(const VulkanContext& context, const HeadsetInfo& info)
        : ctx(context), size{info.eye_width, info.eye_height}
    {
        VkAttachmentDescription color{};
        color.format = HeadsetSession::format;
        color.samples = VK_SAMPLE_COUNT_1_BIT;
        color.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
        color.finalLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
        const VkAttachmentReference reference{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
        VkSubpassDescription subpass{};
        subpass.colorAttachmentCount = 1;
        subpass.pColorAttachments = &reference;
        VkRenderPassCreateInfo create{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
        create.attachmentCount = create.subpassCount = 1;
        create.pAttachments = &color;
        create.pSubpasses = &subpass;
        VK_CHECK(vkCreateRenderPass(ctx.device(), &create, nullptr, &pass));
    }
    void record(VkCommandBuffer cb, const HeadsetSession::Targets& targets)
    {
        for (size_t i = 0; i < 2; ++i)
        {
            VkFramebufferCreateInfo create{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
            create.renderPass = pass;
            create.attachmentCount = create.layers = 1;
            create.pAttachments = &targets[i];
            create.width = size.width;
            create.height = size.height;
            VK_CHECK(vkCreateFramebuffer(ctx.device(), &create, nullptr, &framebuffers.emplace_back()));
            VkRenderPassBeginInfo begin{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
            begin.renderPass = pass;
            begin.framebuffer = framebuffers.back();
            begin.renderArea.extent = size;
            const VkClearValue color{{{i == 0 ? 1.0f : 0.0f, i == 0 ? 0.0f : 1.0f, 0.2f, 1.0f}}}; // (0.2 of the light)
            begin.clearValueCount = 1;
            begin.pClearValues = &color;
            vkCmdBeginRenderPass(cb, &begin, VK_SUBPASS_CONTENTS_INLINE);
            vkCmdEndRenderPass(cb);
        }
    }
    ~ColoredEyes()
    {
        ctx.wait_idle(); // the last frames use them
        for (const VkFramebuffer framebuffer : framebuffers)
        {
            vkDestroyFramebuffer(ctx.device(), framebuffer, nullptr);
        }
        vkDestroyRenderPass(ctx.device(), pass, nullptr);
    }
    ColoredEyes(const ColoredEyes&) = delete;
    ColoredEyes& operator=(const ColoredEyes&) = delete;

  private:
    const VulkanContext& ctx;
    VkExtent2D size;
    VkRenderPass pass = VK_NULL_HANDLE;
    std::vector<VkFramebuffer> framebuffers;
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
        HeadsetSession session(ctx, HeadsetRuntime::find());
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
                         .stick_in = true,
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
            check(got.stick_in == set.stick_in && got.stick_presses, hand + "the stick is pressed in");
            check(got.up_down, hand + "a controller with two buttons above each other");
        }

        ColoredEyes eyes(ctx, session.info());
        session.end_frame(*frame, {256, 272}, [&](VkCommandBuffer cb, const auto& images) { eyes.record(cb, images); });
        check(fake.frames == 1 && fake.pictures == 1, "one picture was shown");
        check(is_color(fake.picture(ctx, 0), 256, 272, {255, 0, 124}), "the left eye gets the left picture");
        check(is_color(fake.picture(ctx, 1), 256, 272, {0, 255, 124}), "the right eye gets the right picture");
        frame = session.begin_frame();
        check(frame && std::abs(frame->dt - 1.0 / 72.0) < 1e-4 && std::abs(frame->period - 1.0 / 72.0) < 1e-4,
              "72 pictures per second");
        session.end_frame(*frame, {256, 272}, [&](VkCommandBuffer cb, const auto& images) { eyes.record(cb, images); });

        session.vibrate(1, 0.6f, 0.03f);
        check(fake.vibration[0] == 0.0f && fake.vibration[1] == 0.6f, "vibration of the right hand");

        HeadsetInfo half = session.info();
        half.eye_width /= 2, half.eye_height /= 2;
        ColoredEyes small(ctx, half);
        frame = session.begin_frame();
        session.end_frame(*frame, {128, 136},
                          [&](VkCommandBuffer cb, const auto& images) { small.record(cb, images); });
        check(is_color(fake.picture(ctx, 1), 128, 136, {0, 255, 124}), "a smaller picture, in the same images");

        fake.change_state(XR_SESSION_STATE_VISIBLE);
        check(session.poll() == State::Visible, "the headset's own menu is open");
        frame = session.begin_frame();
        check(frame && frame->valid && !frame->hands[0].tracked && !frame->hands[1].tracked,
              "the hands belong to that menu");
        session.end_frame(*frame, {128, 136},
                          [&](VkCommandBuffer cb, const auto& images) { small.record(cb, images); });

        fake.sees_room = false;
        const int before = fake.pictures;
        frame = session.begin_frame();
        check(frame && !frame->valid, "it does not know where it is");
        session.end_frame(*frame, {128, 136},
                          [&](VkCommandBuffer, const auto&) { check(false, "nothing to draw then"); });
        check(fake.pictures == before, "a frame without a picture");
        fake.sees_room = true;

        fake.change_state(XR_SESSION_STATE_STOPPING);
        fake.change_state(XR_SESSION_STATE_IDLE);
        check(session.poll() == State::Idle && !session.running() && !session.begin_frame(), "taken off");
        fake.change_state(XR_SESSION_STATE_READY);
        check(session.poll() == State::Active && session.begin_frame().has_value(), "and put on again");
    }
    check_clean("after a session");

    // How many pictures per second
    fake.rates = {72.0f, 80.0f, 90.0f, 120.0f};
    {
        HeadsetSession session(ctx, HeadsetRuntime::find());
        check(session.info().rates == fake.rates, "what the headset offers");
        session.poll();
        ColoredEyes eyes(ctx, session.info());
        const auto draw = [&](int count) {
            HeadsetFrame last;
            for (int i = 0; i < count; ++i)
            {
                session.poll();
                last = *session.begin_frame();
                session.end_frame(last, {256, 272},
                                  [&](VkCommandBuffer cb, const auto& images) { eyes.record(cb, images); });
            }
            return last;
        };
        const auto is = [&](const HeadsetFrame& frame, double rate) {
            return std::abs(frame.dt * rate - 1.0) < 1e-3 && std::abs(frame.period * rate - 1.0) < 1e-3 && !frame.late;
        };
        check(is(draw(3), 72.0) && fake.requested_rates.empty(), "its own rate if nothing else is wanted");
        session.set_rate(120.0f);
        check(is(draw(3), 120.0) && fake.requested_rates == std::vector{120.0f} && fake.drawings == 12, "120");
        session.set_rate(45.0f);
        draw(1);
        const int pictures = fake.pictures, drawings = fake.drawings;
        check(is(draw(5), 45.0) && fake.requested_rates == std::vector{120.0f, 90.0f}, "45: half of 90");
        check(fake.pictures == pictures + 10 && fake.drawings == drawings + 10, "each picture is shown twice");
        fake.change_state(XR_SESSION_STATE_STOPPING);
        fake.change_state(XR_SESSION_STATE_IDLE);
        session.poll();
        fake.change_state(XR_SESSION_STATE_READY);
        draw(2);
        check(fake.requested_rates == std::vector{120.0f, 90.0f, 90.0f}, "asked for again after a break");
        fake.halves = true;
        draw(2);
        const int then = fake.pictures;
        check(is(draw(3), 45.0) && fake.pictures == then + 3,
              "45 if the headset leaves out every second one by itself");
        fake.halves = false;
        draw(2);
        check(is(draw(3), 45.0), "and if it no longer does");
        session.set_rate(0.0f);
        check(is(draw(3), 72.0) && fake.requested_rates.back() == 0.0f, "as it likes");
        fake.sees_room = false;
        session.set_rate(40.0f);
        const int none = fake.pictures;
        for (int i = 0; i < 3; ++i)
        {
            const auto frame = session.begin_frame();
            session.end_frame(*frame, {256, 272}, [](VkCommandBuffer, const auto&) {});
        }
        check(fake.pictures == none + 1, "the old picture is shown once more, then none");
    }
    check_clean("with other rates");

    fake.knows_floor = false;
    {
        HeadsetSession session(ctx, HeadsetRuntime::find());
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
            HeadsetSession session(ctx, HeadsetRuntime::find());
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
        const auto wait_until = [&](Change wanted) { return wait_for([&] { return c.update() == wanted; }); };
        check(c.update() == Change::None && !c.session() && fake.sessions == 0, "off: it looks for nothing");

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
        check(c.update() == Change::State && c.state() == State::Active && c.update() == Change::None, "worn");

        fake.lose_instance();
        check(c.update() == Change::Disconnected && !c.session() && c.wanted() &&
                  c.problem() == "The connection to the headset was lost.",
              "gone: " + c.problem());
        check(wait_until(Change::Connected) && fake.sessions == 2, "and back again");
        fake.fail("xrPollEvent", XR_ERROR_SESSION_LOST);
        check(c.update() == Change::Disconnected && c.wanted() &&
                  contains(c.problem(), "was lost (xrPollEvent: XR_ERROR_SESSION_LOST)"),
              "gone in the middle of it: " + c.problem());
        fake.fail("xrCreateSession", XR_ERROR_RUNTIME_FAILURE);
        check(wait_until(Change::Problem) && c.wanted() &&
                  c.problem() == "VR could not start: xrCreateSession: XR_ERROR_RUNTIME_FAILURE",
              "does not start: " + c.problem());
        check(wait_until(Change::Connected) && c.update() == Change::State, "starts the next time");

        fake.change_state(XR_SESSION_STATE_STOPPING);
        fake.change_state(XR_SESSION_STATE_IDLE);
        fake.change_state(XR_SESSION_STATE_EXITING);
        check(c.update() == Change::Disconnected && !c.wanted() && !c.session() && c.problem().empty(),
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
        check(c.update() == Change::Disconnected && !c.session(), "switched off");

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

// A part of a large picture is the same as a small picture.
void test_part_of_picture(const VulkanContext& ctx)
{
    std::cout << "headset: a part of the picture\n";
    ImageFrame window(ctx);
    const ImGuiLayer ui(ctx, window.render_pass());
    Scene scene(ctx);
    View view;
    View* views[] = {&view};
    const ObjectId sphere = scene.add_mesh("sphere", proc::gen::icosphere(1.0, 4)).id;
    view.settings.show_nodes = true;
    view.settings.highlight.outline_width = 4.0f;
    scene.sync_views(views);
    Selection selection;
    selection.set({.object = sphere});
    const ViewDrawLists lists = scene.draw_lists(view, selection);
    check(!lists.highlight.empty(), "the sphere is selected");
    RoomItems room;
    room.tunnel.strength = 0.8f;
    room.tunnel.radius = 0.4f;
    room.tunnel.eye.translation().y() = 1.6f;
    view.camera.distance = 2.4f; // so near that it reaches the edges of the picture
    for (const int samples : {1, 4})
    {
        ViewportRenderer small(ctx, VkSampleCountFlagBits(samples)), large(ctx, VkSampleCountFlagBits(samples));
        small.resize(200, 176);
        large.resize(328, 304);
        const auto picture = [&](const ViewportRenderer& renderer) {
            ctx.immediate_submit([&](VkCommandBuffer cb) {
                renderer.record(cb, view.camera.frustum(1.0f), lists.items, lists.glyphs, lists.highlight,
                                view.settings, {}, room);
            });
            return read_image(ctx, renderer.image(), uint32_t(renderer.size().x()), uint32_t(renderer.size().y()),
                              VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
        };
        const RgbaImage expected = picture(small), all = picture(large);
        check(all.width == 328 && all.height == 304, "all of it at first");
        large.draw_part(200, 176);
        const RgbaImage part = picture(large);
        check(part.width == 200 && part.height == 176 && part.rgba == expected.rgba,
              std::format("{}x MSAA: a part is like a small picture", samples));
        large.draw_part(1000, 1000);
        check(picture(large).rgba == all.rgba, std::format("{}x MSAA: all of it again", samples));
        ctx.wait_idle();
    }
}

// With a light in the room, a place on a surface is as bright from wherever it is seen.
void test_light(const VulkanContext& ctx)
{
    std::cout << "headset: a light that stays where it is\n";
    ImageFrame window(ctx);
    const ImGuiLayer ui(ctx, window.render_pass());
    Scene scene(ctx);
    scene.add_mesh("sphere", proc::gen::icosphere(1.0, 5));
    ViewportRenderer renderer(ctx, VK_SAMPLE_COUNT_1_BIT);
    renderer.resize(400, 400);
    View view;
    View* views[] = {&view};
    view.settings.show_edges = view.settings.tint_back_faces = false;
    const Eigen::Vector3f light(-0.4f, 1.0f, 0.6f);

    // One thick arrow along x, instead of the sphere.
    proc::GlyphSet arrow;
    arrow.positions = {-2.0f, 0.0f, 0.0f};
    arrow.vectors = {1.0f, 0.0f, 0.0f};
    const GpuGlyphs glyphs(ctx, arrow);
    const GlyphDrawItem arrow_item{
        .glyphs = &glyphs, .length_scale = 4.0f, .uniform_length = true, .shaft_radius = 0.45f};

    struct Look
    {
        const char* name;
        bool inside = false, gap = false, transparent = false, arrow = false;
    };
    for (const Look& look : {Look{"a surface"}, Look{"seen from inside", true}, Look{"exploded", false, true},
                             Look{"transparent", false, false, true}, Look{"an arrow", false, false, false, true}})
    {
        view.settings.explode.enabled = look.gap;
        view.settings.explode.value = look.gap ? 1e-4f : 0.0f; // (next to nothing: no place is in a gap)
        view.settings.surface_opacity = look.transparent ? 0.7f : 1.0f;
        check(!look.gap || settle(scene, view.settings), "the exploded view is there");
        view.settings.explode.value = look.gap ? 1e-4f : 0.0f; // (next to nothing: no place is in a gap)
        scene.sync_views(views);
        const std::vector<DrawItem> items = look.arrow ? std::vector<DrawItem>{} : scene.draw_items(view);
        check(!look.gap || items.at(0).cells, "drawn cell by cell");
        // The same places on it, seen by a head that turns, from one spot.
        Frustum eye;
        eye.eye = look.inside ? Vector3d(0.1, 0.0, 0.6) : Vector3d(0.0, 0.3, 3.2);
        eye.half = {0.9f, 0.9f};
        eye.z_near = 0.05f;
        eye.z_far = 20.0f;
        const auto brightness = [&](const RoomItems& room, float turn, float nod) {
            eye.orientation =
                Eigen::AngleAxisf(turn, Eigen::Vector3f::UnitY()) * Eigen::AngleAxisf(nod, Eigen::Vector3f::UnitX());
            ctx.immediate_submit([&](VkCommandBuffer cb) {
                renderer.record(cb, eye, items,
                                look.arrow ? std::span(&arrow_item, 1) : std::span<const GlyphDrawItem>{}, {},
                                view.settings, {}, room);
            });
            const RgbaImage image =
                read_image(ctx, renderer.image(), 400, 400, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
            const Eigen::Matrix4f to_picture = eye.projection_matrix() * eye.view_matrix();
            std::vector<int> out;
            for (int i = 0; i < 9; ++i)
            {
                const float a = 0.35f * float(i % 3 - 1), b = 0.35f * float(i / 3 - 1);
                const float side = look.inside ? -1.0f : 1.0f;
                const Eigen::Vector3f on = look.arrow
                                               ? Eigen::Vector3f(2.0f * a, 0.45f * std::sin(b), 0.45f * std::cos(b))
                                               : Eigen::Vector3f(std::sin(a), std::sin(b),
                                                                 side * std::sqrt(1.0f - std::sin(a) * std::sin(a) -
                                                                                  std::sin(b) * std::sin(b)));
                const Eigen::Vector4f clip = to_picture * on.homogeneous();
                const auto x = size_t(200.0f * (1.0f + clip.x() / clip.w())),
                           y = size_t(200.0f * (1.0f + clip.y() / clip.w()));
                out.push_back(x < 400 && y < 400 ? image.rgba[4 * (y * 400 + x)] : -1);
            }
            return out;
        };
        const auto most_different = [&](const RoomItems& room) {
            const std::vector<int> straight = brightness(room, 0.0f, 0.0f);
            int most = 0;
            for (const auto& [turn, nod] : {std::pair{0.35f, 0.0f}, std::pair{-0.3f, 0.25f}, std::pair{0.1f, -0.35f}})
            {
                const std::vector<int> turned = brightness(room, turn, nod);
                for (size_t i = 0; i < turned.size(); ++i)
                {
                    check(turned[i] >= 0 && straight[i] >= 0, "in the picture");
                    most = std::max(most, std::abs(turned[i] - straight[i]));
                }
            }
            return most;
        };
        RoomItems room;
        const int headlight = most_different(room);
        room.light = light;
        const int fixed = most_different(room);
        check(fixed <= 9 && headlight >= 15,
              std::format("{}: the head turns, its brightness changes by {} (light at the head: {})", look.name, fixed,
                          headlight));
        const std::vector<int> b = brightness(room, 0.0f, 0.0f);
        // (the inside is lit like a room with a window behind the light: its floor is the brighter side)
        const int top = b[7], bottom = b[1];
        check(look.inside ? bottom > top + 15 : top > bottom + 15,
              std::format("{}: lit from above: {} at the top, {} at the bottom", look.name, top, bottom));
        check(*std::min_element(b.begin(), b.end()) > 25, std::format("{}: nothing is just dark", look.name));
    }
    ctx.wait_idle();
}

// What is near the viewer looks the same whether the scene around them is small or kilometers wide.
void test_beside_viewer(const VulkanContext& ctx)
{
    std::cout << "headset: in a huge scene\n";
    ImageFrame window(ctx);
    const ImGuiLayer ui(ctx, window.render_pass());
    ViewportRenderer renderer(ctx, VK_SAMPLE_COUNT_1_BIT);
    renderer.resize(400, 400);
    const auto shape = [&](const proc::Mesh64& mesh) {
        return GpuMesh(ctx, build_mesh_geometry(mesh, proc::TopologyMode::Boundary, /*origin=*/Vector3d::Zero()));
    };
    const GpuMesh ball = shape(proc::gen::uv_sphere(48, 24));
    std::vector<WireVertex> vertices;
    add_line(vertices, Eigen::Vector3f::Zero(), -Eigen::Vector3f::UnitZ());
    const Buffer line =
        Buffer::create_device_local(ctx, std::span<const WireVertex>(vertices), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);

    // A wall a meter ahead. In the large scene, 4 km wide, it is somewhere far from the middle. (All these numbers are
    // exact, also as float.)
    const Vector3d lo(-0.5, 1.0, -1.0625), hi(0.5, 2.0, -1.0), somewhere(0.75, -0.5, 0.875);
    Placement small, large;
    large.scale = 2048.0;
    large.position = -large.scale * somewhere;
    const GpuMesh walls[] = {shape(proc::gen::box(lo, hi, 16, 16, 1)),
                             shape(proc::gen::box(large.to_scene(lo), large.to_scene(hi), 16, 16, 1))};

    RenderSettings settings;
    size_t different = 0, drawn = 0;
    for (int i = 0; i < 12; ++i)
    {
        // a head that hardly moves
        EyeView eye;
        eye.pose = Eigen::Translation3d(0.0031 * i, 1.6 + 0.0017 * i, -0.0023 * i) *
                   Eigen::AngleAxisd(0.011 * i - 0.06, Vector3d(0.3, 1.0, 0.2).normalized());
        Isometry3d hand = Isometry3d::Identity();
        hand.translation() = Vector3d(0.12, 1.45, -0.4);
        RgbaImage pictures[2];
        for (const int k : {0, 1})
        {
            const Placement& place = k == 0 ? small : large;
            DrawItem wall;
            wall.mesh = &walls[k];
            RoomItems room;
            room.light = Eigen::Vector3f(-0.4f, 1.0f, 0.6f);
            room.between_eyes = place.to_scene(eye.pose.translation()).cast<float>();
            DrawItem prop;
            prop.mesh = &ball;
            prop.model = place.model_of(hand) * Eigen::Vector4d(0.03, 0.02, 0.05, 1.0).asDiagonal();
            room.props.push_back(prop);
            MarkItem ray;
            ray.vertices = &line;
            ray.count = 2;
            ray.edges = ray.smooth = true;
            ray.model = place.model_of(hand);
            room.pointers.push_back(ray);
            const Frustum frustum = eye_frustum(eye, place, ClipRange{});
            ctx.immediate_submit([&](VkCommandBuffer cb) {
                renderer.record(cb, frustum, std::span(&wall, 1), {}, {}, settings, {}, room);
            });
            pictures[k] = read_image(ctx, renderer.image(), 400, 400, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
        }
        for (size_t p = 0; p < pictures[0].rgba.size(); p += 4)
        {
            const int apart = std::abs(int(pictures[0].rgba[p]) - int(pictures[1].rgba[p]));
            different += apart > 12;
            drawn += pictures[0].rgba[p] != pictures[0].rgba[0];
        }
    }
    check(drawn > 200'000 && different < drawn / 2000, std::format("{} of {} pixels are different", different, drawn));
    ctx.wait_idle();
}

// The lines on the floor are around the person, wherever they are, but do not walk with them.
void test_floor(const VulkanContext& ctx)
{
    std::cout << "headset: the floor\n";
    ImageFrame window(ctx);
    const ImGuiLayer ui(ctx, window.render_pass());
    ViewportRenderer renderer(ctx, VK_SAMPLE_COUNT_1_BIT);
    constexpr int size = 400;
    renderer.resize(size, size);
    const HeadsetProps props(ctx);
    Placement place; // (the scene does not matter)
    place.scale = 37.0;
    place.rotation = Eigen::AngleAxisd(1.1, Vector3d(1.0, 2.0, -0.5).normalized());
    place.position = {3.0, -20.0, 11.0};
    const RenderSettings settings;
    const Vector3d person(7.1, 1.7, -4.3);
    // From 4 m above: 2 cm per pixel. Looking down, up in the picture is away (-z).
    EyeView eye;
    eye.pose = Eigen::Translation3d(person.x(), 4.0, person.z()) *
               Eigen::AngleAxisd(-0.5 * std::numbers::pi, Vector3d::UnitX());
    const auto picture_with = [&](const Vector3d& head) {
        Isometry3d pose = Isometry3d::Identity();
        pose.translation() = head;
        std::vector<MarkItem> marks;
        props.add_floor(place, pose, settings, marks);
        const Frustum frustum = eye_frustum(eye, place, ClipRange{});
        ctx.immediate_submit(
            [&](VkCommandBuffer cb) { renderer.record(cb, frustum, {}, {}, {}, settings, marks, RoomItems{}); });
        return read_image(ctx, renderer.image(), size, size, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    };
    const RgbaImage here = picture_with(person), walked = picture_with(person + Vector3d(0.31, 0.1, -0.22));
    double nearby = 0.0, outside = 0.0, off_the_lines = 0.0, changed = 0.0;
    const auto background = here.rgba[0];
    for (int y = 0; y < size; ++y)
    {
        for (int x = 0; x < size; ++x)
        {
            const size_t at = 4 * (size_t(y) * size + size_t(x));
            const Eigen::Vector2d floor(person.x() + 8.0 * ((x + 0.5) / size - 0.5),
                                        person.z() + 8.0 * ((y + 0.5) / size - 0.5));
            const double distance = (floor - Eigen::Vector2d(person.x(), person.z())).norm();
            const double light = std::abs(int(here.rgba[at]) - int(background));
            const Eigen::Array2d to_line = (2.0 * floor.array() - (2.0 * floor.array()).round()).abs() / 2.0;
            nearby = distance < 1.0 ? std::max(nearby, light) : nearby;
            outside = distance > 3.55 ? std::max(outside, light) : outside;
            off_the_lines = to_line.minCoeff() > 0.05 ? std::max(off_the_lines, light) : off_the_lines;
            changed =
                distance < 0.6 ? std::max(changed, std::abs(double(here.rgba[at]) - double(walked.rgba[at]))) : changed;
        }
    }
    check(nearby > 20.0 && outside == 0.0, std::format("lines around the person: {}, far away: {}", nearby, outside));
    check(off_the_lines == 0.0, std::format("every 50 cm in the room, whoever stands where: {}", off_the_lines));
    check(changed <= 1.0, std::format("they stay when the person walks: {}", changed));
    ctx.wait_idle();
}

// The same with everything that a head sees: the menu stays as it is while the scene around it is as large as it gets.
void test_menu_in_huge_scene(const VulkanContext& ctx)
{
    std::cout << "headset: the menu in a huge scene\n";
    FakeHeadset& fake = fake_headset();
    fake.reset();
    fake.width = fake.height = 1024;
    ImageFrame window(ctx);
    const ImGuiLayer ui(ctx, window.render_pass());
    Scene scene(ctx);
    View view;
    Selection selection;
    proc::Mesh64 sphere = proc::gen::uv_sphere(48, 24);
    for (double& x : sphere.points)
    {
        x += 40.3; // (many meshes do not lie around zero)
    }
    scene.add_mesh("sphere", sphere);
    View* views[] = {&view};
    HeadsetMode mode(ctx, scene, selection, 5ms);
    mode.settings.hints = Hints::Never;
    mode.settings.auto_resolution = false;
    mode.settings.hands.grow_inside = false;
    mode.set_enabled(true);
    check(wait_for([&] {
              mode.update();
              return mode.running();
          }),
          "connected: " + mode.status().problem);
    fake.hands[0].tracked = fake.hands[1].tracked = true;
    fake.hands[0].grip = fake.hands[0].aim = FakeHeadset::at(-0.4, 1.0, 0.6);
    // It points at the right side of the sphere: that stays there, and the middle moves away as the sphere grows.
    const Vector3d hand(0.6, 1.2, 0.2);
    fake.hands[1].grip = Eigen::Translation3d(hand) * Isometry3d::Identity();
    fake.hands[1].aim = looking(hand, {0.18, 1.245, -0.75});
    const auto draw = [&](int frames) {
        for (int i = 0; i < frames; ++i)
        {
            mode.update();
            scene.sync_views(views);
            mode.frame(view);
        }
    };
    draw(3);
    fake.hands[0].menu = true;
    draw(2);
    fake.hands[0].menu = false;
    RoomPanel panel(1.0); // where the menu is
    panel.show(fake.head);
    const Vector3d start = panel.pose() * Vector3d(0.05, 0.02, 0.5);

    // Pictures of a head that looks at the middle of the menu from close by and hardly moves
    const auto look = [&] {
        std::vector<RgbaImage> out;
        for (int i = 0; i < 6; ++i)
        {
            fake.head = looking(start + Vector3d(0.0011, 0.0007, -0.0013) * i, panel.pose().translation());
            draw(2);
            out.push_back(fake.picture(ctx, 0, /*over=*/true));
        }
        return out;
    };
    const double scale = mode.hands().placement().scale;
    const std::vector<RgbaImage> before = look();
    check(mode.hands().looks()[1].hit.has_value(), "the right hand points at the sphere");
    fake.hands[1].stick = {0.0f, 1.0f};
    double last = 0.0;
    for (int i = 0; i < 200 && last != mode.hands().placement().scale; ++i)
    {
        last = mode.hands().placement().scale;
        draw(30);
    }
    fake.hands[1].stick = {0.0f, 0.0f};
    const std::vector<RgbaImage> after = look();
    size_t different = 0, all = 0, text = 0;
    for (size_t k = 0; k < before.size(); ++k)
    {
        const uint32_t w = before[k].width, h = before[k].height;
        check(w > 100 && after[k].width == w && after[k].height == h, "the menu is there");
        for (uint32_t y = 2 * h / 5; y < 3 * h / 5; ++y)
        {
            for (uint32_t x = 2 * w / 5; x < 3 * w / 5; ++x)
            {
                const size_t p = 4 * (size_t(y) * w + x);
                different += std::abs(int(before[k].rgba[p]) - int(after[k].rgba[p])) > 8;
                text += before[k].rgba[p] > 100;
                ++all;
            }
        }
    }
    check(last > 1000.0 * scale && text > 100 && different * 1000 < all,
          std::format("{:.0f} times as large: {} of {} pixels are different, {} are text", last / scale, different, all,
                      text));
}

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
        mode.settings.auto_resolution = false; // (not up to how fast this GPU is)
        mode.settings.msaa_samples = 1;
        mode.settings.calm_lines = CalmLines::Filter; // (every picture for itself)
        mode.settings.hints = Hints::Never;
        mode.settings.floor = false;
        const auto draw = [&](int frames) {
            HeadsetMode::Done all;
            for (int i = 0; i < frames; ++i)
            {
                mode.update();
                scene.sync_views(views);
                const HeadsetMode::Done done = mode.frame(view);
                all.selected |= done.selected;
                all.open = done.open ? done.open : all.open;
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

        // the stick pressed in: the exploded view, and back
        for (const bool on : {true, false})
        {
            fake.hands[1].stick_in = true;
            draw(3);
            check(view.settings.explode.enabled != on, "nothing yet");
            fake.hands[1].stick_in = false;
            draw(2);
            check(view.settings.explode.enabled == on, on ? "the exploded view" : "and back");
        }

        // the other one: the cards beside the hands
        const auto cards = [&] {
            std::vector<MarkItem> marks;
            return mode.add_room(view, marks).pictures;
        };
        const auto press = [&](std::initializer_list<size_t> sticks) {
            for (const bool on : {true, false})
            {
                for (const size_t hand : sticks)
                {
                    fake.hands[hand].stick_in = on;
                }
                draw(2);
            }
        };
        check(cards().empty(), "no hints");
        press({0});
        check(cards().size() == 2 && !view.settings.explode.enabled, "a click shows them");
        press({0, 1});
        check(cards().size() == 2 && !view.settings.explode.enabled, "both sticks do nothing");
        const double width = cards()[0].model.col(0).norm();
        for (const auto& [resolution, larger] :
             {std::pair{0.6f, 1.5}, {0.62f, 1.5}, {0.95f, 1.0}, {0.4f, 2.0}, {1.0f, 1.0}})
        {
            mode.settings.resolution = resolution;
            draw(2);
            check(std::abs(cards()[0].model.col(0).norm() / width - larger) < 1e-3,
                  std::format("with a resolution of {} they are {} times as large", resolution, larger));
        }
        press({0});
        check(cards().empty(), "and hides them");
        mode.settings.hints = Hints::AtFirst;
        draw(2);
        check(cards().size() == 2, "at first they are there");
        press({0});
        check(cards().empty(), "until they are switched off");
        mode.settings.hints = Hints::Always;
        draw(2);
        check(cards().size() == 2, "what is chosen later counts");
        mode.settings.hints = Hints::Never;
        draw(2);
        check(cards().empty(), "never");

        // looking through it
        const RgbaImage opaque = fake.picture(ctx, 0);
        view.settings.surface_opacity = 0.4f;
        for (int i = 0; i < 10; ++i)
        {
            fake.head.translation().x() = 0.02 * i;
            draw(1);
        }
        fake.head.translation().x() = 0.0;
        draw(10);
        check(fake.picture(ctx, 0).rgba != opaque.rgba && problem().empty(), "a transparent sphere");
        view.settings.surface_opacity = 1.0f;
        draw(1);
        check(fake.picture(ctx, 0).rgba == opaque.rgba, "and as before");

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
            check(with.light && !room.light, "the light of the room is for those who are in it");
            fake.head.linear() = Eigen::AngleAxisd(0.5, Vector3d::UnitY()).toRotationMatrix();
            draw(2);
            const RoomItems turned = mode.add_room(view, hidden);
            check(turned.light && (*turned.light - *with.light).norm() < 1e-5f, "it does not turn with the head");
            fake.head.linear().setIdentity();
            draw(2);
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
        {
            // It has pictures of its own, with all pixels whatever the resolution of the others.
            fake.head.linear() = Eigen::Quaterniond::FromTwoVectors(-Vector3d::UnitZ(), Vector3d(-0.5, -0.2, -0.8))
                                     .toRotationMatrix(); // (to the left, where it is)
            const auto menu = [&](float resolution) {
                mode.settings.resolution = resolution;
                draw(3);
                return fake.picture(ctx, 0, /*over=*/true);
            };
            const RgbaImage sharp = menu(1.0f), same = menu(0.5f);
            check(sharp.width > 60 && sharp.rgba == same.rgba && fake.picture(ctx, 0).width == 128,
                  std::format("the menu keeps its pixels: {} x {}", sharp.width, sharp.height));
            // Where it hangs in the room it looks like it was drawn into the pictures of the eyes, which happens when
            // the monitor shows both. With a hand in front of it.
            const Vector3d panel = fake.quads[0].pose.translation();
            const std::array hands = fake.hands;
            fake.hands[1].tracked = true;
            fake.hands[1].grip = looking(0.45 * fake.head.translation() + 0.55 * panel, panel);
            fake.hands[1].aim = fake.hands[1].grip;
            mode.settings.resolution = 1.0f;
            draw(3);
            const std::array below{fake.picture(ctx, 0), fake.picture(ctx, 1)};
            const std::array over{fake.picture(ctx, 0, true), fake.picture(ctx, 1, true)};
            const std::array quads = fake.quads;
            const MonitorView monitor = std::exchange(mode.settings.monitor, MonitorView::BothEyes);
            draw(3);
            for (int eye = 0; eye < 2; ++eye)
            {
                const RgbaImage wanted = fake.picture(ctx, eye);
                const auto compare = [&](const Isometry3d& moved, double larger) {
                    FakeHeadset::Quad quad = quads[size_t(eye)];
                    quad.pose = quad.pose * moved;
                    quad.size *= larger;
                    return differences(wanted, below[size_t(eye)], over[size_t(eye)], quad, fake.eye_view(eye));
                };
                const auto [with, without] = compare(Isometry3d::Identity(), 1.0);
                check(without > 15.0 && with < 0.25 * without,
                      std::format("eye {}: it is where it belongs: {:.1f}, without it {:.1f}", eye, with, without));
                // (what is left are the texts, which are blurred there: anywhere else it fits worse)
                double next =
                    std::min(compare(Isometry3d::Identity(), 1.03).first, compare(Isometry3d::Identity(), 0.97).first);
                for (const double by : {-0.01, 0.01}) // m
                {
                    next = std::min({next, compare(FakeHeadset::at(by, 0.0, 0.0), 1.0).first,
                                     compare(FakeHeadset::at(0.0, by, 0.0), 1.0).first});
                    const Eigen::AngleAxisd turn(5.0 * by, Vector3d::UnitZ());
                    next = std::min(next, compare(Isometry3d(turn), 1.0).first);
                }
                check(with < next, std::format("eye {}: and only there: {:.2f}, {:.2f}", eye, with, next));
            }
            mode.settings.monitor = monitor;
            fake.hands = hands;
            size_t opaque = 0, none = 0;
            for (size_t p = 3; p < sharp.rgba.size(); p += 4)
            {
                opaque += sharp.rgba[p] > 200;
                none += sharp.rgba[p] == 0;
            }
            check(opaque > sharp.rgba.size() / 4 / 2 && none > 0,
                  std::format("{} of {} pixels are the menu, {} nothing", opaque, sharp.rgba.size() / 4, none));
            fake.head.linear() = Eigen::AngleAxisd(2.5, Vector3d::UnitY()).toRotationMatrix();
            draw(2);
            check(fake.picture(ctx, 0, true).rgba.empty(), "nothing if one looks elsewhere");
            fake.head.linear().setIdentity();
            mode.settings.resolution = 1.0f;
            draw(2);
            check(problem().empty(), "no problem: " + problem());
        }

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
        check(!mode.window_rests(), "which takes a view in the window");
        mode.next_monitor_view();
        mode.update_cameras(0.01f, {&view});
        check(mode.settings.monitor == MonitorView::Off && mode.window_rests() && !mode.shows_pictures() &&
                  !view.camera.head && view.camera.distance == distance && !mode.caption().empty(),
              "or nothing on the monitor");
        mode.next_monitor_view();
        check(mode.settings.monitor == MonitorView::RightEye && !mode.window_rests(), "then the first one again");
        mode.settings.monitor = MonitorView::BothEyes;
        mode.update_cameras(0.01f, {&view});
        check(view.camera.target == target && view.camera.distance == distance, "then the camera is the user's again");
        draw(4); // (as rarely as that if the computer is slow)
        check(mode.shows_pictures() && mode.pictures()[0] && mode.pictures()[1], "both pictures");

        mode.settings.msaa_samples = 4;
        draw(2);
        check(problem().empty() && drawn(fake.picture(ctx, 0)) > 0.05, "with smooth edges: " + problem());

        // less work around the middle of the pictures
        const auto with = [&](float saving) {
            mode.settings.outer_saving = saving;
            draw(16); // (it waits until the slider rests, and the GPU's times come a bit later)
            const auto parts = mode.gpu_sections();
            const bool two = std::any_of(parts.begin(), parts.end(),
                                         [](const auto& part) { return part.first.starts_with("outer "); });
            return std::pair{fake.picture(ctx, 0), parts.empty() || two == (saving > 0.0f)};
        };
        const auto [full, one_part] = with(0.0f);
        check(one_part, "one part");
        for (const auto& [calm, sharpness] : {std::pair{CalmLines::Off, 0.5f}, std::pair{CalmLines::Filter, 0.0f},
                                              std::pair{CalmLines::OverTime, 0.0f}})
        {
            mode.settings.calm_lines = calm;
            mode.settings.sharpness = sharpness;
            draw(2);
            check(fake.picture(ctx, 0).rgba != full.rgba, std::format("calm lines: {}, {}", int(calm), sharpness));
        }
        mode.settings.calm_lines = CalmLines::Filter;
        mode.settings.sharpness = HeadsetSettings{}.sharpness;
        for (const float saving : {0.2f, 0.5f, 0.8f, 1.0f})
        {
            const auto [picture, two_parts] = with(saving);
            // The middle, where the eye rests, is as before.
            const float left = std::tan(-0.9f), right = std::tan(0.7f), up = std::tan(0.75f), down = std::tan(-0.8f);
            const EyeView eye{.pose = fake.head * FakeHeadset::at(-0.032, 0.0, 0.0), // (xrLocateViews() of the fake)
                              .center = {0.5f * (left + right), 0.5f * (up + down)},
                              .half = {0.5f * (right - left), 0.5f * (up - down)}};
            const VkRect2D middle = EyePicture::middle_of(eye_frustum(eye, {}, {}), {picture.width, picture.height},
                                                          0.34f, resting_gaze(eye, fake.head));
            size_t different = 0, inside = 0;
            for (size_t p = 0; p < std::min(full.rgba.size(), picture.rgba.size()) / 4; ++p)
            {
                const int d = std::abs(int(full.rgba[4 * p]) - int(picture.rgba[4 * p]));
                different += d > 25;
                const int x = int(p % picture.width) - middle.offset.x, y = int(p / picture.width) - middle.offset.y;
                const int w = int(middle.extent.width), h = int(middle.extent.height);
                inside += d > 3 && std::hypot(2.0 * x / w - 1.0, 2.0 * y / h - 1.0) < 0.36;
            }
            // (lavapipe, the CPU as a GPU, leaves out a line now and then, another one in each picture)
            const bool gpu = ctx.properties().deviceType != VK_PHYSICAL_DEVICE_TYPE_CPU;
            check(inside < (gpu ? 1 : 300), std::format("{}: {} pixels of the middle differ", saving, inside));
            check(two_parts, "two parts");
            check(picture.rgba.size() == full.rgba.size() && different > 0 && different < full.rgba.size() / 4 / 20,
                  std::format("{}: the same scene, not in every pixel: {}", saving, different));
        }
        const int made = fake.drawings;
        for (int i = 0; i < 20; ++i) // a slider that is dragged
        {
            mode.settings.outer_saving = 0.04f * float(i);
            draw(1);
            check(mode.gpu_sections().size() > 0 || i < 5, "it does not make new images all the time");
        }
        check(fake.drawings >= made + 40, "and goes on drawing");
        mode.settings.outer_saving = 0.5f;
        draw(16);

        // fewer pictures
        mode.settings.picture_rate = 40.0f; // (this headset has nothing to offer: its 72, and half of that is too few)
        const int shown = fake.pictures, drawn_before = fake.drawings;
        draw(4);
        const int each = (fake.drawings - drawn_before) / 4; // (two for the eyes, and two for the menu if it is seen)
        check(fake.pictures == shown + 4 && each >= 2, "still each of them");
        fake.rate = 90.0;
        mode.settings.picture_rate = 45.0f;
        draw(1); // (it finds out)
        const int shown_then = fake.pictures, drawn_then = fake.drawings;
        draw(4);
        check(fake.pictures == shown_then + 8 && fake.drawings == drawn_then + 4 * each,
              "every second one is the last again");
        check(mode.status().times->late() == 0, "which is not late");
        fake.rate = 72.0;
        mode.settings.picture_rate = 0.0f;
        draw(2);

        // on time
        mode.settings.auto_resolution = true;
        check(mode.status().picture_width == 256 && mode.picture_part() == Eigen::Vector2f::Ones(), "all pixels");
        check(contains(headset_figures(mode.status()), "256 x 272 per eye (100 %)"), headset_figures(mode.status()));
        fake.rate = 1e6; // no GPU is that fast
        const auto smaller = [&](int most) {
            for (int i = 0; i < most && mode.status().picture_width == 256; ++i)
            {
                draw(1);
            }
            draw(1);
            return mode.status().picture_width < 256;
        };
        if (smaller(200)) // (else the GPU has no clock)
        {
            const HeadsetStatus now = mode.status();
            const RgbaImage lowered = fake.picture(ctx, 0);
            check(lowered.width == now.picture_width && lowered.height == now.picture_height && lowered.width == 152 &&
                      lowered.height == 160,
                  std::format("a slow GPU gets fewer pixels: {} x {}", lowered.width, lowered.height));
            check(drawn(lowered) > 0.05, "with the same scene");
            check(mode.picture_part().x() < 0.6f && mode.picture_part().x() > 0.58f, "the monitor shows this part");
            check(contains(headset_figures(now), "152 x 160 per eye (59 %)"), headset_figures(now));
            check(mode.settings.resolution == PicturePace::least, "the setting is what is drawn");
            mode.settings.auto_resolution = false;
            mode.settings.resolution = 0.8f;
            draw(100);
            check(mode.settings.resolution == 0.8f && fake.picture(ctx, 0).width == 208, "the user's value stays");
            mode.settings.resolution = 1.0f;
            draw(1);
            check(fake.picture(ctx, 0).width == 256, "all pixels again");
            mode.settings.auto_resolution = true;
        }
        fake.rate = 72.0;

        mode.settings.auto_resolution = false;
        mode.settings.resolution = 1.0f;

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

        // another mesh takes the place of the scene, which the hands had moved
        mode.settings.hints = Hints::Never;
        fake.hands[0].aim = looking({-0.3, 1.2, -0.1}, center());
        fake.hands[0].grip = FakeHeadset::at(-0.3, 1.2, -0.1);
        draw(3);
        fake.hands[0].squeeze = 1.0f;
        draw(3);
        for (int i = 0; i < 20; ++i)
        {
            fake.hands[0].aim.translation().y() += 0.02;
            fake.hands[0].grip.translation().y() += 0.02;
            draw(1);
        }
        fake.hands[0].squeeze = 0.0f;
        draw(3);
        const double high = center().y();
        scene.clear();
        scene.add_mesh("another", proc::gen::uv_sphere(24, 12)); // (as large as the last one)
        draw(2);
        check(center().y() < high - 0.2 && std::abs(center().x()) < 0.01,
              std::format("it is in front of the viewer again: {:.2f} m, {:.2f} m before", center().y(), high));

        scene.clear();
        selection.clear();
        draw(2);
        check(problem().empty() && mode.running(), "an empty scene");

        // the menu, which offers meshes at once
        const std::filesystem::path file = "somewhere.vtu";
        const std::filesystem::path dir =
            std::filesystem::temp_directory_path() / std::format("mesh_viewer_test_{:08x}", std::random_device{}());
        std::filesystem::create_directories(dir);
        std::ofstream(dir / file) << "x";
        mode.settings.mesh_folder = dir.string();
        fake.hands[0].menu = true;
        draw(2);
        fake.hands[0].menu = false;
        RoomPanel panel(1.0); // where it is
        panel.show(fake.head);
        // A click with the right hand, there on the menu (0..1 from its top left)
        std::optional<std::filesystem::path> chosen;
        const auto click = [&](double right, double down) {
            const Vector3d at =
                panel.pose() * Vector3d((right - 0.5) * RoomPanel::width, (0.5 - down) * RoomPanel::width, 0.0);
            fake.hands[1].grip = FakeHeadset::at(0.2, 1.2, -0.1);
            fake.hands[1].aim = looking({0.2, 1.2, -0.1}, at);
            for (const float trigger : {0.0f, 1.0f, 0.0f})
            {
                fake.hands[1].trigger = trigger;
                for (int i = 0; i < 12; ++i)
                {
                    const auto open = draw(1).open;
                    chosen = open ? open : chosen;
                }
            }
        };
        for (double down = 0.15; down < 0.75 && !chosen; down += 0.015)
        {
            click(0.3, down);
        }
        check(chosen == dir / file, "a mesh chosen in the menu: " + (chosen ? chosen->string() : "none"));

        // the resolution there: more pixels than recommended, but the headset gets no larger pictures
        mode.settings.auto_resolution = true;
        mode.settings.resolution = 0.8f;
        click(0.64, 0.04);
        for (double down = 0.35; down < 0.75 && mode.settings.auto_resolution; down += 0.015)
        {
            click(0.75, down);
        }
        const auto handed_over = [&](uint32_t w, uint32_t h) {
            const RgbaImage picture = fake.picture(ctx, 0);
            return picture.width == w && picture.height == h && problem().empty();
        };
        const uint32_t sharper = mode.status().picture_width;
        check(!mode.settings.auto_resolution && mode.settings.resolution > 1.1f && sharper > 280 &&
                  std::abs(double(sharper) - 256.0 * mode.settings.resolution) <= 4.0 && handed_over(256, 272),
              std::format("the slider in the menu: {:.0f} %, {} pixels wide", 100.0f * mode.settings.resolution,
                          sharper));
        mode.settings.resolution = 1.02f;
        mode.settings.auto_resolution = true;
        draw(2);
        check(mode.status().picture_width == 264 && handed_over(256, 272),
              std::format("the automatic goes above 100 %, too: {} pixels", mode.status().picture_width));
        mode.settings.resolution = 1.5f;
        draw(3);
        check(mode.status().picture_width == 384 && mode.status().picture_height == 408 &&
                  mode.settings.resolution == 1.5f && handed_over(256, 272),
              "up to 150 %");
        mode.settings.auto_resolution = false;
        mode.settings.resolution = 0.75f;
        draw(2);
        check(mode.status().picture_width == 192 && handed_over(192, 208), "with fewer pixels it gets just those");
        mode.settings.resolution = 1.0f;
        draw(2);
        check(mode.status().picture_width == 256 && handed_over(256, 272), "and all of them again");
        std::filesystem::remove_all(dir);

        mode.set_enabled(false);
        check(mode.update() && !mode.status().connected && mode.caption().empty(), "off");
        check(fake.open_objects() == 0, "nothing is left of it");
        mode.set_enabled(true);
        check(connect(), "on again");
        draw(2);
    }
    check_clean("after the end");
}

// Meshes that are added while somebody looks at the scene.
void test_added_mesh(const VulkanContext& ctx)
{
    std::cout << "headset: a mesh is added to the scene\n";
    FakeHeadset& fake = fake_headset();
    fake.reset();
    ImageFrame window(ctx);
    const ImGuiLayer ui(ctx, window.render_pass());
    Scene scene(ctx);
    View view;
    Selection selection;
    View* views[] = {&view};
    const ObjectId first = scene.add_mesh("first", proc::gen::uv_sphere(48, 24)).id;
    {
        HeadsetMode mode(ctx, scene, selection, 5ms);
        mode.settings.auto_resolution = false;
        mode.settings.hints = Hints::Never;
        mode.settings.floor = false;
        const auto draw = [&](int frames) {
            for (int i = 0; i < frames; ++i)
            {
                mode.update();
                scene.update({});
                scene.sync_views(views);
                mode.frame(view);
            }
        };
        mode.set_enabled(true);
        check(wait_for([&] {
                  mode.update();
                  return mode.running();
              }),
              "connected");
        fake.hands[0].tracked = fake.hands[1].tracked = true;
        fake.hands[0].grip = fake.hands[0].aim = FakeHeadset::at(-0.3, 1.0, 0.3);
        fake.hands[1].grip = fake.hands[1].aim = FakeHeadset::at(0.3, 1.0, 0.3);
        draw(3);
        // Where a mesh is drawn, in the room, and its radius
        const auto drawn_at = [&](ObjectId id) {
            ViewDrawLists lists = scene.draw_lists(view, {});
            mode.move_parts(lists);
            const auto it = std::find_if(lists.items.begin(), lists.items.end(),
                                         [&](const DrawItem& item) { return item.object == id; });
            check(it != lists.items.end(), "it is drawn");
            // (its geometry is relative to `origin`, the middle)
            const Vector3d middle = it->model.topRightCorner<3, 1>();
            return std::pair{mode.hands().placement().to_room(middle),
                             double(scene.find(id)->world_radius()) * mode.hands().placement().scale};
        };
        // moved a bit: the scene stays where it is from now on
        fake.hands[1].stick = {1.0f, 0.0f};
        draw(5);
        fake.hands[1].stick = {0.0f, 0.0f};
        draw(3);
        const Vector3d before = drawn_at(first).first;

        const Vector3d far(400.0, -30.0, 1200.0);
        const ObjectId other = scene.add_mesh("from another file", proc::gen::uv_sphere(24, 12), far).id;
        draw(3);
        const auto [a, a_radius] = drawn_at(first);
        const auto [b, b_radius] = drawn_at(other);
        const Vector3d way = b - a;
        check((a - before).norm() < 1e-4, "the scene stays where it is");
        check(way.norm() > a_radius + b_radius && way.norm() < 1.3 * (a_radius + b_radius) &&
                  way.x() > 0.99 * way.norm() && std::abs(way.y()) < 1e-3,
              std::format("it stands to the right of the other one, {:.2f} m from it", way.norm()));
        fake.hands[1].aim = looking({0.4, 1.2, 0.1}, b);
        fake.hands[1].grip = fake.hands[1].aim;
        draw(3);
        const auto hit = mode.hands().looks()[1].hit;
        check(hit && hit->part == other, "a hand finds it there");

        // taken out from there, and back
        fake.hands[1].trigger = 1.0f;
        draw(3);
        for (int i = 0; i < 8; ++i) // pulled
        {
            fake.hands[1].grip.translation().z() += 0.03;
            fake.hands[1].aim.translation().z() += 0.03;
            draw(1);
        }
        draw(60);
        check(mode.hands().parts().contains(other) && (drawn_at(other).first - b).norm() > 0.2, "taken");
        fake.hands[1].grip.translation() += Vector3d(0.3, 0.3, 0.2);
        fake.hands[1].aim.translation() += Vector3d(0.3, 0.3, 0.2);
        draw(5);
        fake.hands[1].trigger = 0.0f;
        draw(5);
        fake.hands[1].secondary = true;
        draw(1);
        fake.hands[1].secondary = false;
        draw(40);
        check((drawn_at(other).first - b).norm() < 1e-3, "B brings it back beside the first one");

        // Close to the others in its file, it belongs there.
        const ObjectId part = scene.add_mesh("a part", proc::gen::uv_sphere(24, 12), Vector3d(0.0, 2.5, 0.0)).id;
        draw(3);
        const Vector3d wanted = mode.hands().placement().to_room(Vector3d(0.0, 2.5, 0.0));
        check((drawn_at(part).first - wanted).norm() < 1e-4, "a mesh that belongs to the others is in its own place");

        scene.remove(first);
        scene.remove(part);
        draw(3);
        check(mode.status().problem.empty() && mode.running(), "the others are removed");
        mode.set_enabled(false);
        mode.update();
        ViewDrawLists lists = scene.draw_lists(view, {});
        mode.move_parts(lists);
        check((lists.items[0].model.topRightCorner<3, 1>() - far).norm() < 1e-3, "without VR it is in its own place");
    }
    check_clean("after that");
}

} // namespace

void test_headset_mode(const VulkanContext& ctx)
{
    fake_headset().gpu = ctx.properties().deviceName;
    test_session(ctx);
    test_unavailable(ctx);
    test_connection(ctx);
    test_part_of_picture(ctx);
    test_light(ctx);
    test_beside_viewer(ctx);
    test_floor(ctx);
    test_menu_in_huge_scene(ctx);
    test_mode(ctx);
    test_added_mesh(ctx);
}

void test_headset_application(const std::filesystem::path& out_dir)
{
    std::cout << "headset: the application with it\n";
    namespace fs = std::filesystem;
    using enum stereo::Glasses;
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
    struct Case
    {
        std::string name;
        MonitorView monitor;
        std::optional<stereo::Glasses> glasses; // stereo on the monitor: compared with the case before
    };
    ColorFringes flat;
    for (const auto& [name, monitor, glasses] :
         {Case{"vr_both", MonitorView::BothEyes, {}}, Case{"vr_both_stereo", MonitorView::BothEyes, RedCyan},
          Case{"vr_right", MonitorView::RightEye, {}}, Case{"vr_right_stereo", MonitorView::RightEye, GreenMagenta},
          Case{"vr_spectator", MonitorView::Scene, {}}, Case{"vr_spectator_stereo", MonitorView::Scene, RedCyan},
          Case{"vr_off", MonitorView::Off, {}}})
    {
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
        config.stereo = glasses.has_value();
        config.glasses = glasses;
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
        const ColorFringes fringes = color_fringes(files[0]);
        check(!glasses || (fringes.red > flat.red + 300 && fringes.green > flat.green + 300),
              std::format("{}: things for one eye only, {} and {} pixels (without stereo {} and {})", name, fringes.red,
                          fringes.green, flat.red, flat.green));
        flat = fringes;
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

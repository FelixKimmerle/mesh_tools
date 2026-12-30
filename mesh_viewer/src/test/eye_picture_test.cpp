#include "eye_picture_test.hpp"

#include "check.hpp"
#include "render/eye_picture.hpp"
#include "render/mesh_geometry.hpp"
#include "render/picture_history.hpp"
#include "scene/scene.hpp"
#include "ui/imgui_layer.hpp"
#include "vulkan/context.hpp"
#include "vulkan/image.hpp"
#include "vulkan/image_frame.hpp"

#include "core/generators/surface_generators.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <format>
#include <functional>
#include <iostream>
#include <span>
#include <string>
#include <thread>
#include <vector>

using namespace mesh_tools;
using namespace mesh_tools::viewer;
using Eigen::Vector2f;
using Eigen::Vector3d;
using Eigen::Vector3f;

namespace
{

constexpr uint32_t width = 480, height = 440;
constexpr VkFormat format = VK_FORMAT_R8G8B8A8_SRGB;

// Where straight ahead is not the middle of the picture, as in a headset.
Frustum looking(const Vector3f& eye, const Vector3f& target)
{
    Frustum f;
    f.eye = eye.cast<double>();
    const Vector3f back = (eye - target).normalized();
    const Vector3f right = Vector3f::UnitY().cross(back).normalized();
    Eigen::Matrix3f axes;
    axes << right, back.cross(right), back;
    f.orientation = Eigen::Quaternionf(axes);
    f.half = {1.05f, 0.95f};
    f.center = {0.21f, -0.09f};
    f.z_near = 0.02f;
    f.z_far = 100.0f;
    return f;
}

void test_parts()
{
    const Frustum eye = looking({1.0f, 0.4f, 3.0f}, Vector3f::Zero());
    const VkExtent2D size{width, height};
    const Vector2f all{float(width), float(height)};
    const VkRect2D middle = EyePicture::middle_of(eye, size, 0.4f);
    check(std::abs(float(middle.extent.width) - 0.4f * all.x()) <= 8.0f &&
              std::abs(float(middle.extent.height) - 0.4f * all.y()) <= 8.0f,
          std::format("the middle: {} x {}", middle.extent.width, middle.extent.height));
    const Vector2f from(float(middle.offset.x), float(middle.offset.y));
    const Vector2f to = from + Vector2f(float(middle.extent.width), float(middle.extent.height));
    const Vector2f ndc = (from + to).cwiseQuotient(all) - Vector2f::Ones();
    check(eye.ray_direction(ndc).normalized().dot(eye.forward()) > 0.9999f, "it is straight ahead");
    const Frustum part = EyePicture::part_of(eye, all, from, to);
    float worst = 0.0f;
    for (const Vector2f& p : {Vector2f(-1.0f, -1.0f), Vector2f(0.3f, 0.9f), Vector2f(1.0f, -0.2f)}) // -1..1 in the part
    {
        const Vector2f pixel = from + 0.5f * (p + Vector2f::Ones()).cwiseProduct(to - from);
        const Vector2f there = 2.0f * pixel.cwiseQuotient(all) - Vector2f::Ones();
        worst = std::max(worst, (part.ray_direction(p) - eye.ray_direction(there)).norm());
    }
    check(worst < 1e-5f, "a pixel of it sees the same as in the whole picture");

    for (const Vector2f& center : {Vector2f(3.0f, 0.0f), Vector2f(-3.0f, 2.0f), Vector2f(0.9f, -0.9f)})
    {
        Frustum aside = eye;
        aside.center = center; // straight ahead is at the edge, or not in the picture at all
        const VkRect2D r = EyePicture::middle_of(aside, size, 0.4f);
        check(r.offset.x >= 0 && r.offset.y >= 0 && r.offset.x + r.extent.width <= width &&
                  r.offset.y + r.extent.height <= height && r.extent.width == middle.extent.width,
              "the middle stays in the picture");
    }
    const Vector2f gaze(-0.13f, 0.21f);
    const VkRect2D there = EyePicture::middle_of(eye, size, 0.4f, gaze);
    const Vector2f at(float(there.offset.x) + 0.5f * float(there.extent.width),
                      float(there.offset.y) + 0.5f * float(there.extent.height));
    const Vector3f seen =
        eye.orientation.conjugate() * eye.ray_direction(2.0f * at.cwiseQuotient(all) - Vector2f::Ones());
    check((seen.head<2>() / -seen.z() - gaze).norm() < 0.005f, "the middle is where the eye looks");
    const VkRect2D everything = EyePicture::middle_of(eye, size, 1.0f);
    check(everything.offset.x == 0 && everything.offset.y == 0 && everything.extent.width == width &&
              everything.extent.height == height,
          "a middle of 100 % is the whole picture");
}

class Headset // its image
{
  public:
    explicit Headset(const VulkanContext& ctx, VkExtent2D size = {width, height})
        : m_ctx(ctx), m_image(ctx, {.width = size.width,
                                    .height = size.height,
                                    .format = format,
                                    .usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT})
    {
    }
    RgbaImage draw(EyePicture& eye, const Frustum& frustum, const ViewDrawLists& lists, const RenderSettings& settings,
                   const RoomItems& room)
    {
        m_ctx.immediate_submit([&](VkCommandBuffer cb) {
            eye.record(cb, m_image.view(), frustum, lists.items, lists.glyphs, lists.highlight, settings, lists.marks,
                       room);
        });
        const VkExtent2D filled = eye.handed_over();
        return read_image(m_ctx, m_image.handle(), filled.width, filled.height,
                          VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL);
    }

  private:
    const VulkanContext& m_ctx;
    Image m_image;
};

int difference(const RgbaImage& a, const RgbaImage& b, size_t pixel)
{
    int most = 0;
    for (size_t c = 0; c < 4; ++c)
    {
        most = std::max(most, std::abs(int(a.rgba[4 * pixel + c]) - int(b.rgba[4 * pixel + c])));
    }
    return most;
}

double share_of(const RgbaImage& a, const RgbaImage& b, int tolerance) // of the pixels that differ by more
{
    size_t n = 0;
    for (size_t p = 0; p < a.rgba.size() / 4; ++p)
    {
        n += difference(a, b, p) > tolerance;
    }
    return a.rgba.size() == b.rgba.size() ? double(n) / double(a.rgba.size() / 4) : 1.0;
}

// Of blocks of pixels, so large that lines and steps do not matter: how they differ on average and at most. Of what is
// not the background in one of them.
std::pair<double, double> brightness(const RgbaImage& a, const RgbaImage& b)
{
    constexpr uint32_t block = 40;
    double sum = 0.0, worst = 0.0;
    size_t blocks = 0;
    for (uint32_t y0 = 0; y0 + block <= a.height; y0 += block)
    {
        for (uint32_t x0 = 0; x0 + block <= a.width; x0 += block)
        {
            double light_a = 0.0, light_b = 0.0;
            bool drawn = false;
            for (uint32_t y = y0; y < y0 + block; ++y)
            {
                for (uint32_t x = x0; x < x0 + block; ++x)
                {
                    const size_t p = 4 * (size_t(y) * a.width + x);
                    light_a += std::pow(a.rgba[p] / 255.0, 2.2);
                    light_b += std::pow(b.rgba[p] / 255.0, 2.2);
                    drawn = drawn || a.rgba[p] != a.rgba[0];
                }
            }
            const auto shown = [](double light) { return 255.0 * std::pow(light / double(block * block), 1.0 / 2.2); };
            const double d = shown(light_a) - shown(light_b);
            if (drawn)
            {
                sum += d;
                worst = std::max(worst, std::abs(d));
                ++blocks;
            }
        }
    }
    return {blocks > 0 ? sum / double(blocks) : 0.0, worst};
}

struct Look
{
    std::string name;
    std::function<void(RenderSettings&)> set;
};

void test_pictures(const VulkanContext& ctx)
{
    Scene scene(ctx);
    const ObjectId torus = scene.add_mesh("torus", proc::gen::torus(1.0, 0.4, 160, 80), Vector3d(0.0, 0.0, 0.0)).id;
    scene.add_mesh("sphere", proc::gen::icosphere(0.35, 4), Vector3d(0.0, 0.0, 0.0));
    Selection selection;
    selection.set({.object = torus});

    EyePicture full(ctx, {.samples = 4}, format);
    // Another way to the same picture.
    EyePicture in_two(ctx, {.samples = 4, .middle = 0.4f, .outer_samples = 4}, format);
    EyePicture lighter(ctx, {.samples = 4, .middle = 0.4f}, format);
    EyePicture coarse(ctx, {.samples = 4, .middle = 0.3f, .outer_samples = 4, .outer_scale = 0.7f}, format);
    EyePicture* const all[] = {&full, &in_two, &lighter, &coarse};
    const Vector2f gaze(0.05f, -0.18f);
    for (EyePicture* eye : all)
    {
        eye->resize(width, height);
        eye->look_at(gaze);
    }
    const bool smooth = ctx.max_usable_samples(VK_SAMPLE_COUNT_4_BIT) == VK_SAMPLE_COUNT_4_BIT;
    Headset headset(ctx);
    RoomItems room;
    room.light = Vector3f(0.4f, 1.0f, 0.5f).normalized();
    room.tunnel.strength = 0.8f;
    room.tunnel.radius = 0.9f;
    room.between_eyes = Vector3f(0.1f, 0.1f, 0.1f); // (moves with the eye below)

    const Look looks[] = {
        {"surface and edges", [](RenderSettings&) {}},
        {"edges and nodes", [](RenderSettings& s) { s.show_surface = false, s.show_nodes = true; }},
        {"transparent", [](RenderSettings& s) { s.surface_opacity = 0.4f; }},
        {"exploded",
         [](RenderSettings& s) {
             s.explode.enabled = true;
             s.explode.value = s.explode.gap;
         }},
    };
    // From outside, near, through the hole, from inside of the torus.
    const Frustum eyes[] = {looking({0.3f, 1.2f, 2.6f}, Vector3f::Zero()), looking({0.9f, 0.7f, 0.9f}, {0.7f, 0, 0.7f}),
                            looking({0.0f, 1.6f, 0.1f}, Vector3f::Zero()),
                            looking({1.0f, 0.1f, 0.0f}, {0, 0.1f, 1.0f})};
    for (const Look& look : looks)
    {
        View view;
        View* views[] = {&view};
        look.set(view.settings);
        view.settings.highlight.outline_width = 3.0f;
        scene.update(view.settings);
        for (int i = 0; i < 1000 && scene.busy(); ++i)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            scene.update(view.settings);
        }
        scene.sync_views(views);
        for (const bool selected : {false, true})
        {
            const ViewDrawLists lists = scene.draw_lists(view, selected ? selection : Selection{});
            double other = 0.0, rounded = 0.0, inside = 0.0, mean = 0.0, worst = 0.0, light_mean = 0.0, drawn = 0.0,
                   hidden = 0.0;
            for (const Frustum& eye : eyes)
            {
                room.between_eyes = eye.eye.cast<float>() + eye.orientation * Vector3f(0.03f, 0.0f, 0.0f);
                const RgbaImage expected = headset.draw(full, eye, lists, view.settings, room);
                for (size_t p = 0; p < expected.rgba.size(); p += 4)
                {
                    drawn += expected.rgba[p] != expected.rgba[0] ? 1.0 : 0.0;
                }
                const RgbaImage two = headset.draw(in_two, eye, lists, view.settings, room);
                other = std::max(other, share_of(expected, two, 3));
                in_two.set_skip_hidden(false);
                hidden = std::max(hidden, share_of(headset.draw(in_two, eye, lists, view.settings, room), two, 0));
                in_two.set_skip_hidden(true);

                const RgbaImage light = headset.draw(lighter, eye, lists, view.settings, room);
                const VkRect2D middle = EyePicture::middle_of(eye, {width, height}, 0.4f, gaze);
                size_t wrong = 0;
                const Vector2f half = 0.5f * Vector2f(float(middle.extent.width), float(middle.extent.height));
                for (uint32_t y = 0; y < middle.extent.height; ++y)
                {
                    for (uint32_t x = 0; x < middle.extent.width; ++x)
                    {
                        const Vector2f at = (Vector2f(float(x), float(y)) - half).cwiseQuotient(half);
                        if (at.norm() > 0.98f * (1.0f - EyeQuality{}.border))
                        {
                            continue;
                        }
                        const size_t p = size_t(uint32_t(middle.offset.y) + y) * width + uint32_t(middle.offset.x) + x;
                        wrong += difference(expected, light, p) > 3;
                    }
                }
                inside = std::max(inside, double(wrong) / double(middle.extent.width * middle.extent.height));
                rounded = std::max(rounded, share_of(lighter.read(), light, 0));
                light_mean = std::max(light_mean, std::abs(brightness(expected, light).first));

                const auto [d, w] = brightness(expected, headset.draw(coarse, eye, lists, view.settings, room));
                mean = std::abs(d) > std::abs(mean) ? d : mean;
                worst = std::max(worst, w);
            }
            const std::string name = look.name + (selected ? ", selected" : "");
            check(drawn > 100'000.0, name + ": there is something to see");
            check(!smooth || other < 2e-3, std::format("{}: the same in two parts, but {:.3f} %", name, 100.0 * other));
            check(hidden < 1e-5, std::format("{}: {:.4f} % change without what is covered", name, 100.0 * hidden));
            // (lavapipe leaves out a line now and then, another one in each picture)
            check(inside < 4e-3, std::format("{}: the middle is as before, but {:.3f} %", name, 100.0 * inside));
            check(!smooth || light_mean < 8.0, std::format("{}: as bright: {:.2f}", name, light_mean));
            check(rounded == 0.0, name + ": the window gets the same picture");
            check(!smooth || (std::abs(mean) < 5.0 && worst < 13.0),
                  std::format("{}: as bright with fewer pixels: {:.2f}, at most {:.2f}", name, mean, worst));
        }
    }

    // a lower resolution
    View view;
    View* views[] = {&view};
    scene.sync_views(views);
    const ViewDrawLists lists = scene.draw_lists(view, {});
    const RgbaImage before = headset.draw(in_two, eyes[0], lists, view.settings, room);
    for (EyePicture* eye : {&full, &in_two})
    {
        eye->draw_part(376, 344, 0.78f);
    }
    const RgbaImage one = headset.draw(full, eyes[0], lists, view.settings, room);
    const RgbaImage two = headset.draw(in_two, eyes[0], lists, view.settings, room);
    check(one.width == 376 && one.height == 344 && in_two.read().rgba == two.rgba, "fewer pixels");
    check(!smooth || share_of(one, two, 3) < 2e-3, "the same in two parts with fewer pixels");
    in_two.draw_part(5000, 5000, 1.0f);
    check(in_two.size() == Vector2f(float(width), float(height)) &&
              headset.draw(in_two, eyes[0], lists, view.settings, room).rgba == before.rgba,
          "and all of them again");
    ctx.wait_idle();
}

// Only a part of a picture, to lay over another one.
void test_outline(const VulkanContext& ctx)
{
    Scene scene(ctx);
    scene.add_mesh("torus", proc::gen::torus(1.0, 0.4, 60, 30), Vector3d(0.0, 0.0, 0.0));
    View view;
    View* views[] = {&view};
    scene.sync_views(views);
    const ViewDrawLists lists = scene.draw_lists(view, {});
    const Frustum eye = looking({0.3f, 1.2f, 1.6f}, Vector3f::Zero());
    Headset headset(ctx);
    EyePicture picture(ctx, {.samples = 1}, format);
    picture.resize(width, height);
    RenderSettings settings = view.settings;
    const RgbaImage all = headset.draw(picture, eye, lists, settings, {});
    settings.background[3] = 0.0f;
    // x > 100.5, y > 50, and two lines beside the picture
    picture.set_outline(EyePicture::Outline{Vector3f(1.0f, 0.0f, -100.5f), Vector3f(0.0f, 1.0f, -50.0f),
                                            Vector3f(-1.0f, 0.0f, 1e4f), Vector3f(0.0f, -1.0f, 1e4f)});
    const RgbaImage part = headset.draw(picture, eye, lists, settings, {});
    size_t wrong = 0, seen = 0, empty = 0;
    for (uint32_t y = 0; y < height; ++y)
    {
        for (uint32_t x = 0; x < width; ++x)
        {
            const size_t p = size_t(y) * width + x;
            const int alpha = part.rgba[4 * p + 3];
            if (x < 100 || y < 50)
            {
                wrong += std::any_of(&part.rgba[4 * p], &part.rgba[4 * p] + 4, [](uint8_t v) { return v != 0; });
                continue;
            }
            seen += alpha == 255;
            empty += alpha == 0;
            wrong += x == 100 ? alpha != 0 && std::abs(alpha - 128) > 1 : alpha == 255 && difference(part, all, p) > 1;
        }
    }
    check(wrong < 5 && seen > 10'000 && empty > 10'000,
          std::format("{} wrong pixels, {} of the scene, {} transparent ones", wrong, seen, empty));
    ctx.wait_idle();
}

// One sample per pixel makes a thin sloping line a row of dashes. Around the middle each pixel is an average with its
// neighbors instead.
void test_lines(const VulkanContext& ctx)
{
    Scene scene(ctx);
    scene.add_mesh("torus", proc::gen::torus(1.0, 0.4, 60, 30), Vector3d(0.0, 0.0, 0.0));
    View view;
    View* views[] = {&view};
    scene.sync_views(views);
    const ViewDrawLists lists = scene.draw_lists(view, {});
    const Frustum eye = looking({0.3f, 1.2f, 1.6f}, Vector3f::Zero());
    Headset headset(ctx);
    EyePicture plain(ctx, {.samples = 1}, format), lighter(ctx, {.samples = 4, .middle = 0.4f}, format);
    plain.resize(width, height);
    lighter.resize(width, height);
    const RgbaImage sharp = headset.draw(plain, eye, lists, view.settings, {});
    const RgbaImage soft = headset.draw(lighter, eye, lists, view.settings, {});
    const auto light = [&](uint32_t x, uint32_t y) {
        return std::pow(sharp.rgba[4 * (size_t(y) * width + x)] / 255.0, 2.2);
    };
    const VkRect2D middle = EyePicture::middle_of(eye, {width, height}, 0.4f);
    size_t wrong = 0, changed = 0;
    for (uint32_t y = 1; y + 1 < uint32_t(middle.offset.y); ++y) // above the middle
    {
        for (uint32_t x = 1; x + 1 < width; ++x)
        {
            const double sum = 2.0 * light(x, y) + light(x - 1, y - 1) + light(x, y - 1) + light(x - 1, y) +
                               light(x + 1, y) + light(x, y + 1) + light(x + 1, y + 1);
            const double expected = 255.0 * std::pow(sum / 8.0, 1.0 / 2.2);
            const size_t p = 4 * (size_t(y) * width + x);
            wrong += std::abs(expected - soft.rgba[p]) > 4.0;
            changed += std::abs(int(sharp.rgba[p]) - int(soft.rgba[p])) > 20;
        }
    }
    check(changed > 5000 && wrong < 20, std::format("{} softer pixels, {} wrong ones", changed, wrong));
    ctx.wait_idle();
}

// The filter of the middle, and what it is for: lines that keep their look while the head moves.
void test_calm(const VulkanContext& ctx)
{
    Scene scene(ctx);
    scene.add_mesh("torus", proc::gen::torus(1.0, 0.4, 60, 30), Vector3d(0.0, 0.0, 0.0));
    View view;
    View* views[] = {&view};
    scene.sync_views(views);
    const ViewDrawLists lists = scene.draw_lists(view, {});
    Headset headset(ctx);
    EyePicture whole(ctx, {.samples = 4}, format), lighter(ctx, {.samples = 4, .middle = 0.6f}, format);
    whole.resize(width, height);
    lighter.resize(width, height);
    Frustum eye = looking({0.3f, 1.2f, 1.6f}, Vector3f::Zero());

    // Each pixel is what the shader says of the picture without it, also at the borders.
    const auto value = [](const RgbaImage& image, int x, int y) {
        const int cx = std::clamp(x, 0, int(image.width) - 1), cy = std::clamp(y, 0, int(image.height) - 1);
        return double(image.rgba[4 * (size_t(cy) * image.width + size_t(cx))]);
    };
    const auto around = [&](const RgbaImage& image, int x, int y, double d) {
        const int n = int(d);
        const double beside = d - n; // between two pixels, on each side
        double sum = 0.0;
        for (const int sx : {-1, 1})
        {
            for (const int sy : {-1, 1})
            {
                for (const int fx : {0, 1})
                {
                    for (const int fy : {0, 1})
                    {
                        sum += (fx ? beside : 1.0 - beside) * (fy ? beside : 1.0 - beside) *
                               value(image, x + sx * (n + fx), y + sy * (n + fy));
                    }
                }
            }
        }
        return 0.25 * sum;
    };
    const RgbaImage before = headset.draw(whole, eye, lists, view.settings, {});
    for (const float sharpness : {0.0f, 0.5f, 1.0f})
    {
        whole.set_calm(sharpness);
        const RgbaImage after = headset.draw(whole, eye, lists, view.settings, {});
        size_t wrong = 0, changed = 0;
        for (int y = 0; y < int(height); ++y)
        {
            for (int x = 0; x < int(width); ++x)
            {
                const double near = around(before, x, y, 0.65), far = around(before, x, y, 1.5);
                const double expected = std::clamp((1.0 + sharpness) * near - sharpness * far, 0.0, 255.0);
                wrong += std::abs(expected - value(after, x, y)) > 3.0;
                changed += std::abs(value(before, x, y) - value(after, x, y)) > 8.0;
            }
        }
        check(changed > 10'000 && wrong < 20,
              std::format("sharpness {}: {} pixels change, {} are wrong", sharpness, changed, wrong));
    }

    // A head that turns slowly: how much do places on the torus change from picture to picture?
    const Frustum start = eye;
    const auto flicker = [&](EyePicture& picture) {
        double sum = 0.0;
        size_t n = 0;
        std::vector<double> last;
        for (int i = 0; i < 8; ++i)
        {
            eye.orientation =
                start.orientation *
                Eigen::Quaternionf(Eigen::AngleAxisf(0.0013f * float(i), Vector3f(0.4f, 1.0f, 0.0f).normalized()));
            const RgbaImage image = headset.draw(picture, eye, lists, view.settings, {});
            std::vector<double> now;
            for (int y = -60; y <= 60; ++y)
            {
                for (int x = -60; x <= 60; ++x)
                {
                    // this direction in the picture, which the headset reads between the pixels
                    const Vector3f way = eye.orientation.conjugate() *
                                         (start.orientation * Vector3f(0.004f * float(x), 0.004f * float(y), -1.0f));
                    const Vector2f at = (Vector2f(way.head<2>() / -way.z()) - eye.center).cwiseQuotient(eye.half);
                    const float px = 0.5f * (at.x() + 1.0f) * float(width) - 0.5f,
                                py = 0.5f * (1.0f - at.y()) * float(height) - 0.5f;
                    const int cx = int(std::floor(px)), cy = int(std::floor(py));
                    const double fx = px - float(cx), fy = py - float(cy);
                    now.push_back((1.0 - fy) * ((1.0 - fx) * value(image, cx, cy) + fx * value(image, cx + 1, cy)) +
                                  fy * ((1.0 - fx) * value(image, cx, cy + 1) + fx * value(image, cx + 1, cy + 1)));
                }
            }
            for (size_t k = 0; k < last.size(); ++k, ++n)
            {
                sum += (now[k] - last[k]) * (now[k] - last[k]);
            }
            last = std::move(now);
        }
        return std::sqrt(sum / double(n));
    };
    for (EyePicture* const picture : {&whole, &lighter})
    {
        picture->set_calm({});
        const double as_it_is = flicker(*picture);
        picture->set_calm(0.5f);
        const double calm = flicker(*picture);
        picture->set_calm(0.0f);
        const double calmest = flicker(*picture);
        check(as_it_is > 3.0 && calm < 0.75 * as_it_is && calmest < 0.55 * as_it_is,
              std::format("flicker {:.2f}, calm {:.2f}, soft {:.2f}", as_it_is, calm, calmest));
    }
    // Many pictures with one sample each are calmer than each of them with four, and with the filter.
    EyePicture mixed(ctx, {.samples = 1, .over_time = true}, format);
    mixed.resize(width, height);
    eye = start;
    for (int i = 0; i < 12; ++i)
    {
        headset.draw(mixed, eye, lists, view.settings, {});
    }
    whole.set_calm({});
    const double as_it_is = flicker(whole), over_time = flicker(mixed);
    whole.set_calm(0.5f);
    const double filtered = flicker(whole);
    mixed.set_calm(0.5f);
    const double sharper = flicker(mixed);
    check(over_time < 0.6 * as_it_is && over_time < filtered && sharper < 0.8 * as_it_is && sharper > over_time,
          std::format("flicker {:.2f}, over time {:.2f}, sharper {:.2f}", as_it_is, over_time, sharper));
    ctx.wait_idle();
}

// More pixels than the headset's images have.
void test_made_smaller(const VulkanContext& ctx)
{
    constexpr VkExtent2D images{width, height}, more{width * 3 / 2, height * 3 / 2};
    Scene scene(ctx);
    scene.add_mesh("torus", proc::gen::torus(1.0, 0.4, 60, 30), Vector3d(0.0, 0.0, 0.0));
    View view;
    View* views[] = {&view};
    scene.sync_views(views);
    const ViewDrawLists lists = scene.draw_lists(view, {});
    const Frustum eye = looking({0.3f, 1.2f, 1.6f}, Vector3f::Zero());
    Headset headset(ctx), large_headset(ctx, more);
    EyePicture whole(ctx, {.samples = 4}, format), smaller(ctx, {.samples = 4}, format);
    whole.resize(more.width, more.height);
    whole.draw_part(more.width, more.height, 1.5f);
    smaller.resize(more, images);
    smaller.draw_part(more.width, more.height, 1.5f);
    const RgbaImage drawn = large_headset.draw(whole, eye, lists, view.settings, {});
    const RgbaImage got = headset.draw(smaller, eye, lists, view.settings, {});
    check(smaller.size() == Vector2f(float(more.width), float(more.height)) && got.width == width &&
              got.height == height,
          std::format("{} x {} pixels in an image with {} x {}", more.width, more.height, got.width, got.height));
    check(smaller.read().rgba == got.rgba, "the window gets what the headset gets");

    // Each pixel is what the shader says of the picture that was drawn, also at the borders.
    const auto value = [](const RgbaImage& image, int x, int y) {
        const int cx = std::clamp(x, 0, int(image.width) - 1), cy = std::clamp(y, 0, int(image.height) - 1);
        return double(image.rgba[4 * (size_t(cy) * image.width + size_t(cx))]);
    };
    const auto between = [&](double x, double y) { // (the middle of the first pixel: 0.5)
        x = std::clamp(x, 0.5, more.width - 0.5) - 0.5, y = std::clamp(y, 0.5, more.height - 0.5) - 0.5;
        const int cx = int(x), cy = int(y);
        const double fx = x - cx, fy = y - cy;
        return (1.0 - fy) * ((1.0 - fx) * value(drawn, cx, cy) + fx * value(drawn, cx + 1, cy)) +
               fy * ((1.0 - fx) * value(drawn, cx, cy + 1) + fx * value(drawn, cx + 1, cy + 1));
    };
    const auto wrong_pixels = [&](const RgbaImage& image, const std::function<double(double, double)>& expected) {
        size_t wrong = 0;
        for (int y = 0; y < int(height); ++y)
        {
            for (int x = 0; x < int(width); ++x)
            {
                wrong += std::abs(expected(1.5 * (x + 0.5), 1.5 * (y + 0.5)) - value(image, x, y)) > 3.0;
            }
        }
        return wrong;
    };
    const auto average = [&](double x, double y) {
        constexpr double d = 0.375;
        return 0.25 * (between(x - d, y - d) + between(x + d, y - d) + between(x - d, y + d) + between(x + d, y + d));
    };
    check(wrong_pixels(got, average) < 20, std::format("{} pixels are no average", wrong_pixels(got, average)));
    smaller.set_calm(0.5f);
    const auto around = [&](double x, double y, double d) {
        double sum = 0.0;
        for (const int i : {-1, 0, 1})
        {
            for (const int j : {-1, 0, 1})
            {
                sum += between(x + 1.225 * 1.5 * d * i, y + 1.225 * 1.5 * d * j);
            }
        }
        return sum / 9.0;
    };
    const size_t wrong_calm =
        wrong_pixels(headset.draw(smaller, eye, lists, view.settings, {}), [&](double x, double y) {
            return std::clamp(1.5 * around(x, y, 0.65) - 0.5 * around(x, y, 1.5), 0.0, 255.0);
        });
    check(wrong_calm < 20, std::format("{} pixels are wrong with the filter", wrong_calm));

    // The same with every quality: as bright as with the pixels of the headset, and nothing moves.
    for (const EyeQuality& quality : {EyeQuality{.samples = 4}, EyeQuality{.samples = 4, .middle = 0.5f},
                                      EyeQuality{.samples = 1, .over_time = true}})
    {
        // (its place is easier to see beside a smooth picture, whatever the quality)
        EyePicture plain(ctx, quality, format), smooth(ctx, {.samples = 4}, format), better(ctx, quality, format);
        plain.resize(width, height);
        smooth.resize(width, height);
        better.resize(more, images);
        better.draw_part(more.width, more.height, 1.5f);
        const RgbaImage a = headset.draw(smooth, eye, lists, view.settings, {});
        RgbaImage same, b;
        for (int i = 0; i < (quality.over_time ? 16 : 1); ++i)
        {
            same = headset.draw(plain, eye, lists, view.settings, {});
            b = headset.draw(better, eye, lists, view.settings, {});
        }
        const auto apart = [&](int dx, int dy) {
            double sum = 0.0;
            for (int y = 2; y < int(height) - 2; ++y)
            {
                for (int x = 2; x < int(width) - 2; ++x)
                {
                    sum += std::pow(value(a, x, y) - value(b, x + dx, y + dy), 2.0);
                }
            }
            return std::sqrt(sum / double((width - 4) * (height - 4)));
        };
        const double here = apart(0, 0);
        const double beside = std::min({apart(1, 0), apart(-1, 0), apart(0, 1), apart(0, -1)});
        const auto [mean, worst] = brightness(same, b);
        check(std::abs(mean) < 3.0 && worst < 8.0 && here < 0.6 * beside,
              std::format("middle {}, over time {}: brightness {:.2f}, at most {:.2f}; {:.2f} apart, {:.2f} beside it",
                          quality.middle, quality.over_time, mean, worst, here, beside));
    }

    // Up to the size of the headset's images every pixel arrives as it is.
    smaller.set_calm({});
    whole.draw_part(376, 344, 0.78f);
    smaller.draw_part(376, 344, 0.78f);
    const RgbaImage few = headset.draw(smaller, eye, lists, view.settings, {});
    check(few.width == 376 && few.height == 344 &&
              share_of(large_headset.draw(whole, eye, lists, view.settings, {}), few, 0) == 0.0,
          "fewer pixels: nothing is made smaller");
    ctx.wait_idle();
}

// Where a place was in the picture before.
void test_way_back()
{
    const Frustum now = looking({1.0f, 0.4f, 3.0f}, Vector3f::Zero());
    Frustum before = looking({1.1f, 0.3f, 2.8f}, {0.1f, 0.0f, 0.0f});
    before.center = {0.1f, 0.02f};
    before.half = {0.9f, 1.0f};
    const VkExtent2D size{width, height}, size_before{400, 380};
    const auto way = PictureHistory::way_back(now, size, before, size_before);
    const auto pixel = [](const Frustum& eye, VkExtent2D s, const Vector3d& point) -> Vector3d { // and 1 / depth
        const Vector3d at = eye.orientation.cast<double>().conjugate() * (point - eye.eye);
        const Eigen::Vector2d p =
            (at.head<2>() / -at.z() - eye.center.cast<double>()).cwiseQuotient(eye.half.cast<double>());
        return {0.5 * (p.x() + 1.0) * s.width, 0.5 * (1.0 - p.y()) * s.height, -1.0 / at.z()};
    };
    double worst = 0.0;
    for (const Vector3d& point : {Vector3d(0.0, 0.0, 0.0), Vector3d(0.7, -0.4, 0.3), Vector3d(-2.0, 1.0, -9.0)})
    {
        const Vector3d here = pixel(now, size, point), there = pixel(before, size_before, point);
        const Vector3d found = way * Eigen::Vector4d(here.x(), here.y(), 1.0, here.z());
        worst = std::max(worst, (found.head<2>() / found.z() - there.head<2>()).norm());
    }
    check(worst < 1e-3, std::format("the way back to the last picture: {} px off", worst));
}

// Many pictures become one, but nothing is left of what is gone.
void test_over_time(const VulkanContext& ctx)
{
    Scene scene(ctx);
    scene.add_mesh("torus", proc::gen::torus(1.0, 0.4, 60, 30), Vector3d(0.0, 0.0, 0.0));
    const ObjectId ball = scene.add_mesh("ball", proc::gen::uv_sphere(24, 12), Vector3d(0.0, 0.0, 0.0)).id;
    View view;
    View* views[] = {&view};
    scene.sync_views(views);
    ViewDrawLists lists = scene.draw_lists(view, {});
    const Frustum eye = looking({0.3f, 1.2f, 3.2f}, Vector3f::Zero());
    Headset headset(ctx);

    // A head that keeps still: closer to a picture with 128 samples than any of them.
    constexpr uint32_t fine_scale = 4;
    ViewportRenderer fine(ctx, VK_SAMPLE_COUNT_8_BIT, true);
    fine.resize(fine_scale * width, fine_scale * height);
    fine.set_pixel_scale(float(fine_scale));
    ctx.immediate_submit([&](VkCommandBuffer cb) {
        fine.record(cb, eye, lists.items, lists.glyphs, lists.highlight, view.settings, lists.marks, {});
    });
    const RgbaImage image = read_image(ctx, fine.image(), fine_scale * width, fine_scale * height,
                                       VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    std::vector<double> truth(size_t(width) * height);
    for (size_t p = 0; p < image.rgba.size() / 4; ++p)
    {
        const size_t x = p % image.width / fine_scale, y = p / image.width / fine_scale;
        truth[y * width + x] += double(image.rgba[4 * p]) / (fine_scale * fine_scale);
    }
    const auto error = [&](const RgbaImage& picture) {
        double sum = 0.0;
        for (size_t p = 0; p < truth.size(); ++p)
        {
            sum += std::pow(double(picture.rgba[4 * p]) - truth[p], 2.0);
        }
        return std::sqrt(sum / double(truth.size()));
    };
    EyePicture plain(ctx, {.samples = 1}, format), mixed(ctx, {.samples = 1, .over_time = true}, format);
    plain.resize(width, height);
    mixed.resize(width, height);
    const auto draw = [&](EyePicture& picture, int count) {
        RgbaImage last;
        for (int i = 0; i < count; ++i)
        {
            last = headset.draw(picture, eye, lists, view.settings, {});
        }
        return last;
    };
    const double single = error(draw(plain, 1)), first = error(draw(mixed, 1)), many = error(draw(mixed, 30));
    check(many < 0.6 * single && many < 0.8 * first && first < 1.1 * single,
          std::format("off by {:.1f}, the first of many {:.1f}, many {:.1f}", single, first, many));

    // Fine details keep most of their contrast: all pictures show the same place, although each is shifted.
    const RgbaImage last = draw(mixed, 1);
    double same = 0.0, all = 0.0;
    for (size_t y = 1; y + 1 < height; ++y)
    {
        for (size_t x = 1; x + 1 < width; ++x)
        {
            const size_t p = y * width + x;
            const auto detail = [&](const auto& value) {
                return value(p) - 0.25 * (value(p - 1) + value(p + 1) + value(p - width) + value(p + width));
            };
            const double wanted = detail([&](size_t i) { return truth[i]; });
            same += wanted * detail([&](size_t i) { return double(last.rgba[4 * i]); });
            all += wanted * wanted;
        }
    }
    check(same > 0.65 * all, std::format("{:.2f} of the details are left", same / all));

    // The ball is taken out of the ring. Only edges, which are drawn a bit differently each time, may differ.
    const auto left_over = [&](const RgbaImage& a, const RgbaImage& b) {
        size_t out = 0;
        for (size_t y = 1; y + 1 < height; ++y)
        {
            for (size_t x = 1; x + 1 < width; ++x)
            {
                int most = 0;
                for (const int offset : {-1, 1, -int(width), int(width)})
                {
                    most = std::max(most, difference(b, b, y * width + x) +
                                              std::abs(int(b.rgba[4 * (y * width + x)]) -
                                                       int(b.rgba[4 * size_t(int(y * width + x) + offset)])));
                }
                out += most < 6 && difference(a, b, y * width + x) > 30;
            }
        }
        return out;
    };
    const RgbaImage before = draw(mixed, 1);
    for (DrawItem& item : lists.items)
    {
        if (item.object == ball)
        {
            item.model = Eigen::Affine3d(Eigen::Translation3d(0.9, 0.5, 0.6)).matrix() * item.model;
            item.moves = true;
        }
    }
    const RgbaImage after = draw(mixed, 1);
    mixed.resize(width, height); // (forgets everything)
    const RgbaImage fresh = draw(mixed, 1);
    check(left_over(before, fresh) > 1000 && left_over(after, fresh) < 100,
          std::format("{} pixels change, {} are left over", left_over(before, fresh), left_over(after, fresh)));

    // Transparent surfaces: no depth, so it does without.
    view.settings.surface_opacity = 0.5f;
    check(draw(mixed, 2).rgba == draw(mixed, 1).rgba, "each picture for itself");
    ctx.wait_idle();
}

// Lines of the room (the grid on the floor) keep still while the scene turns, however faint they are.
void test_room_lines(const VulkanContext& ctx)
{
    std::vector<WireVertex> vertices;
    for (int i = -4; i <= 4; ++i)
    {
        const float at = 0.5f * float(i);
        add_line(vertices, {at, 0.0f, -2.0f}, {at, 0.0f, 2.0f});
        add_line(vertices, {-2.0f, 0.0f, at}, {2.0f, 0.0f, at});
    }
    const Buffer lines =
        Buffer::create_device_local(ctx, std::span<const WireVertex>(vertices), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);
    const Frustum in_room = looking({0.1f, 1.6f, 1.5f}, {0.0f, 0.2f, 0.0f});
    const RenderSettings settings;
    Headset headset(ctx);
    EyePicture alone(ctx, {.samples = 1}, format), mixed(ctx, {.samples = 1, .over_time = true}, format);
    alone.resize(width, height);
    mixed.resize(width, height);
    int most = 0;
    size_t drawn = 0;
    for (int i = 0; i < 24; ++i)
    {
        // The scene turns around a point below the middle of the picture: seen from the scene, everything else does.
        const Eigen::Vector3d axis(0.0, 0.0, 0.3);
        const Eigen::Affine3d to_scene = Eigen::Translation3d(axis) *
                                         Eigen::AngleAxisd(-0.02 * i, Eigen::Vector3d::UnitY()) *
                                         Eigen::Translation3d(-axis);
        Frustum eye = in_room;
        eye.eye = to_scene * in_room.eye;
        eye.orientation = Eigen::Quaternionf(to_scene.linear().cast<float>()) * in_room.orientation;
        ViewDrawLists lists;
        MarkItem grid;
        grid.vertices = &lines;
        grid.count = uint32_t(vertices.size());
        grid.edges = grid.smooth = true;
        grid.color = {0.62f, 0.70f, 0.76f, 0.22f};
        grid.model = to_scene.matrix();
        lists.marks.push_back(grid);
        const RgbaImage a = headset.draw(alone, eye, lists, settings, {});
        const RgbaImage b = headset.draw(mixed, eye, lists, settings, {});
        for (size_t p = 0; p < a.rgba.size() / 4; ++p)
        {
            most = std::max(most, difference(a, b, p));
            drawn += difference(a, a, p) + std::abs(int(a.rgba[4 * p]) - int(a.rgba[0])) > 10;
        }
    }
    check(drawn > 24 * 2000 && most <= 3, std::format("lines of the room, {} px: at most {} off", drawn / 24, most));
    ctx.wait_idle();
}

// An element that shows its edges to one eye shows them to the other, too, also seen from the side.
void test_both_eyes(const VulkanContext& ctx)
{
    ViewportRenderer renderer(ctx, VK_SAMPLE_COUNT_1_BIT);
    renderer.resize(width, height);
    int one_sided = 0, one_sided_alone = 0;
    double worst = 0.0, worst_alone = 0.0, faintest = 1.0, strongest = 0.0;
    for (const int n : {4, 7, 12, 20, 34, 58, 100}) // elements along 20 cm
    {
        Scene scene(ctx);
        // Beside the viewer, 6 cm from the middle between their eyes and half a meter ahead.
        scene.add_mesh("wall", proc::gen::box({0.0, 0.0, -1e-4}, {0.2, 0.2, 0.0}, n, n, 1), Vector3d(0.0, 0.0, 0.0));
        View view;
        View* views[] = {&view};
        view.settings.tint_back_faces = view.settings.lighting = false;
        const auto opacity = [&](float side, bool together) { // of the edges, for this eye
            Frustum eye;
            const Vector3f ahead = Vector3f::UnitX(), to_wall = Vector3f::UnitZ();
            const Vector3f between(-0.5f, 0.1f, 0.06f);
            Eigen::Matrix3f axes;
            axes << to_wall, Vector3f::UnitY(), -ahead; // (looks along the wall)
            axes.col(1) = axes.col(2).cross(axes.col(0));
            eye.orientation = Eigen::Quaternionf(axes);
            eye.eye = (between + side * to_wall).cast<double>();
            eye.half = {0.3f, 0.3f};
            eye.z_near = 0.02f;
            RoomItems room;
            if (together)
            {
                room.between_eyes = between;
            }
            RgbaImage pictures[2];
            for (const bool edges : {false, true})
            {
                view.settings.show_edges = edges;
                scene.sync_views(views);
                const std::vector<DrawItem> items = scene.draw_items(view);
                ctx.immediate_submit(
                    [&](VkCommandBuffer cb) { renderer.record(cb, eye, items, {}, {}, view.settings, {}, room); });
                pictures[edges] =
                    read_image(ctx, renderer.image(), width, height, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
            }
            std::vector<int> changes;
            for (size_t p = 0; p < size_t(width) * height; ++p)
            {
                if (const int d = difference(pictures[0], pictures[1], p); d > 0)
                {
                    changes.push_back(d);
                }
            }
            if (changes.size() < 20)
            {
                return 0.0;
            }
            const size_t half = changes.size() / 2;
            std::nth_element(changes.begin(), changes.begin() + std::ptrdiff_t(half), changes.end());
            return changes[half] / 255.0;
        };
        const auto for_one_only = [](double a, double b) { return std::min(a, b) < 0.01 && std::max(a, b) > 0.05; };
        const double left = opacity(-0.032f, true), right = opacity(0.032f, true);
        worst = std::max(worst, std::abs(left - right));
        one_sided += for_one_only(left, right);
        const double left_alone = opacity(-0.032f, false), right_alone = opacity(0.032f, false);
        worst_alone = std::max(worst_alone, std::abs(left_alone - right_alone));
        one_sided_alone += for_one_only(left_alone, right_alone);
        faintest = std::min(faintest, left);
        strongest = std::max(strongest, left);
    }
    check(faintest < 0.02 && strongest > 0.2, std::format("from {:.2f} to {:.2f}", faintest, strongest));
    check(one_sided == 0 && one_sided_alone > 0, "edges show for both eyes or for none");
    // (Not quite the same: one of them sees more lines behind each other.)
    check(worst < 0.15 && worst_alone > 0.3,
          std::format("the edges differ by {:.3f} between the eyes, each on its own by {:.3f}", worst, worst_alone));
    ctx.wait_idle();
}

// What something else will cover is not drawn, and nothing else is missing.
void test_covered(const VulkanContext& ctx)
{
    Scene scene(ctx);
    const proc::Mesh64 torus = proc::gen::torus(1.0, 0.4, 160, 80);
    scene.add_mesh("torus", torus, Vector3d(0.0, 0.0, 0.0));
    View view;
    View* views[] = {&view};
    scene.sync_views(views);
    const std::vector<DrawItem> items = scene.draw_items(view);
    ViewportRenderer renderer(ctx, VK_SAMPLE_COUNT_1_BIT);
    renderer.resize(width, height);
    const Frustum eye = looking({0.3f, 1.2f, 2.2f}, Vector3f::Zero());
    const auto picture = [&] {
        ctx.immediate_submit([&](VkCommandBuffer cb) { renderer.record(cb, eye, items, {}, {}, view.settings); });
        return read_image(ctx, renderer.image(), width, height, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    };
    const RgbaImage all = picture();
    const Vector2f from(130.0f, 100.0f), to(300.0f, 320.0f);
    const Frustum part = EyePicture::part_of(eye, {float(width), float(height)}, from, to);
    renderer.set_covered(part);
    const RgbaImage some = picture();
    const auto background = [](const RgbaImage& image, size_t pixel) {
        const uint8_t* const first = image.rgba.data();
        return std::equal(first + 4 * pixel, first + 4 * pixel + 4, first);
    };
    size_t seen = 0, missing = 0, there = 0;
    for (uint32_t y = 0; y < height; ++y)
    {
        for (uint32_t x = 0; x < width; ++x)
        {
            const size_t p = size_t(y) * width + x;
            const bool covered = float(x) >= from.x() && float(x) < to.x() && float(y) >= from.y() && float(y) < to.y();
            seen += covered && !background(some, p);
            there += covered && !background(all, p);
            missing += !covered && difference(all, some, p) > 0;
        }
    }
    check(there > 10'000 && seen == 0, std::format("{} of {} pixels are drawn, but covered", seen, there));
    check(missing == 0, std::format("{} pixels beside it change", missing));

    size_t total = 0, shown = 0, wrong = 0;
    ChunkCuller plain(eye, Eigen::Matrix4d::Identity()), covering = plain;
    covering.skip_covered(part, Eigen::Matrix4d::Identity());
    const auto in_part = [&](const Vector3f& p) {
        const Vector3f v = eye.orientation.conjugate() * (p - eye.eye.cast<float>());
        const Vector2f at = v.head<2>() / -v.z();
        return ((at - part.center).cwiseAbs() - part.half).maxCoeff() < 0.0f;
    };
    const MeshGeometry geometry = build_mesh_geometry(torus, proc::TopologyMode::Boundary, Vector3d::Zero());
    for (const DrawChunk& chunk : geometry.display.chunks)
    {
        total += plain.shows(chunk);
        shown += covering.shows(chunk);
        bool inside = true;
        for (int corner = 0; corner < 8; ++corner)
        {
            const auto pick = [&](int axis) { return corner >> axis & 1 ? chunk.hi[axis] : chunk.lo[axis]; };
            inside = inside && in_part({pick(0), pick(1), pick(2)});
        }
        wrong += plain.shows(chunk) && covering.shows(chunk) == inside;
    }
    check(shown > 0 && shown < total && wrong == 0,
          std::format("{} of {} chunks are drawn, {} wrong", shown, total, wrong));
    ctx.wait_idle();
}

} // namespace

void test_eye_picture(const VulkanContext& ctx)
{
    std::cout << "eye picture: with less work at its edges\n";
    ImageFrame window(ctx);
    const ImGuiLayer ui(ctx, window.render_pass());
    test_parts();
    test_covered(ctx);
    test_both_eyes(ctx);
    test_outline(ctx);
    test_lines(ctx);
    test_calm(ctx);
    test_made_smaller(ctx);
    test_way_back();
    test_over_time(ctx);
    test_room_lines(ctx);
    test_pictures(ctx);
}

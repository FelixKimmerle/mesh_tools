#include "stereo_test.hpp"

#include "check.hpp"
#include "core/generators/surface_generators.hpp"
#include "immersive/stereo/stereo_eyes.hpp"
#include "immersive/stereo/stereo_settings.hpp"
#include "picking/visible_depths.hpp"
#include "render/anaglyph.hpp"
#include "render/camera.hpp"
#include "render/png.hpp"
#include "render/stereo_picture.hpp"
#include "scene/scene.hpp"
#include "ui/imgui_layer.hpp"
#include "vulkan/context.hpp"
#include "vulkan/image_frame.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <functional>
#include <iostream>
#include <numbers>
#include <random>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

using namespace mesh_tools;
using namespace mesh_tools::viewer;
using namespace mesh_tools::viewer::stereo;
using Eigen::Matrix3f;
using Eigen::Vector2f;
using Eigen::Vector3d;
using Eigen::Vector3f;

namespace
{

std::mt19937 g_random(3); // the same numbers in every run

float uniform(float lo, float hi)
{
    return std::uniform_real_distribution<float>(lo, hi)(g_random);
}
Vector3f random_color()
{
    return {uniform(0.0f, 1.0f), uniform(0.0f, 1.0f), uniform(0.0f, 1.0f)};
}

constexpr std::array all_glasses{Glasses::RedCyan, Glasses::GreenMagenta, Glasses::Own};
constexpr std::array all_methods{ColorMethod::Best, ColorMethod::Plain, ColorMethod::HalfColor, ColorMethod::Gray};

void test_colors()
{
    std::cout << "stereo: colors\n";
    // The published matrices of E. Dubois.
    const auto matrix = [](std::array<float, 9> v) { return Matrix3f(Eigen::Map<Matrix3f>(v.data()).transpose()); };
    const auto differ = [&](Glasses glasses, const std::array<float, 9>& left, const std::array<float, 9>& right) {
        const Mix mix = make_mix({.glasses = glasses, .calibration = usual_calibration(glasses)});
        return std::max((mix.left - matrix(left)).cwiseAbs().maxCoeff(),
                        (mix.right - matrix(right)).cwiseAbs().maxCoeff());
    };
    const float red =
        differ(Glasses::RedCyan, {0.437f, 0.449f, 0.164f, -0.062f, -0.062f, -0.024f, -0.048f, -0.050f, -0.017f},
               {-0.011f, -0.032f, -0.007f, 0.377f, 0.761f, 0.009f, -0.026f, -0.093f, 1.234f});
    const float green =
        differ(Glasses::GreenMagenta, {-0.062f, -0.158f, -0.039f, 0.284f, 0.668f, 0.143f, -0.015f, -0.027f, 0.021f},
               {0.529f, 0.705f, 0.024f, -0.016f, -0.015f, -0.065f, 0.009f, 0.075f, 0.937f});
    check(red < 0.01f && green < 0.03f, std::format("like the published ones: {} and {}", red, green));

    // Gray stays gray, and as bright as it was.
    float worst = 0.0f;
    for (const Glasses glasses : all_glasses)
    {
        for (const ColorMethod method : all_methods)
        {
            for (const float gamma : {1.8f, 2.2f, 2.6f})
            {
                for (const float gray : {0.0f, 0.02f, 0.3f, 0.7f, 1.0f})
                {
                    const Vector3f v = Vector3f::Constant(gray);
                    const Mix mix = make_mix({.glasses = glasses,
                                              .method = method,
                                              .calibration = usual_calibration(glasses),
                                              .gamma = gamma});
                    worst = std::max(worst, (mix(v, v) - v).cwiseAbs().maxCoeff());
                }
            }
        }
    }
    check(worst < 0.004f, std::format("gray stays gray: {} off", worst));

    // With pure lenses and nothing to correct, each eye's colors come from its own picture only.
    for (const Glasses glasses : {Glasses::RedCyan, Glasses::GreenMagenta})
    {
        const Lenses lenses = lenses_of(glasses, {});
        for (const ColorMethod method : all_methods)
        {
            const Mix mix = make_mix({.glasses = glasses, .method = method});
            const Vector3f a = random_color(), b = random_color(), other = random_color();
            check((mix(a, b) - mix(a, other)).cwiseProduct(lenses.left).norm() < 1e-4f &&
                      (mix(a, b) - mix(other, b)).cwiseProduct(lenses.right).norm() < 1e-4f,
                  "each eye sees its own picture");
        }
        // Eyes swapped: the same with the pictures swapped.
        const Vector3f a = random_color(), b = random_color();
        check((make_mix({.glasses = glasses, .swap_eyes = true})(a, b) - make_mix({.glasses = glasses})(b, a)).norm() <
                  1e-5f,
              "swapped eyes");
    }
    const Mix plain = make_mix({.glasses = Glasses::RedCyan, .method = ColorMethod::Plain});
    check((plain({0.3f, 0.4f, 0.5f}, {0.6f, 0.7f, 0.8f}) - Vector3f(0.3f, 0.7f, 0.8f)).norm() < 1e-3f,
          "plain: red from the left picture, the rest from the right one");
    const Mix colorless = make_mix({.saturation = 0.0f});
    const Vector3f sure = colorless({1.0f, 0.2f, 0.1f}, {1.0f, 0.2f, 0.1f});
    check(sure.maxCoeff() - sure.minCoeff() < 0.004f, "no color strength: gray");
    const Mix darker = make_mix({.calibration = {.balance = -0.5f}});
    const Vector3f light = darker.to_light(darker(Vector3f::Ones(), Vector3f::Ones()));
    check(std::abs(light.x() - 0.5f) < 0.01f && light.y() > 0.99f, "balance: a darker left picture");

    // For lenses that were not measured: about the same as for those that were.
    const Mix own = make_mix({.glasses = Glasses::Own, .own_lenses = lenses_of(Glasses::RedCyan, {})});
    const Mix known = make_mix({.glasses = Glasses::RedCyan});
    check((own.left - known.left).cwiseAbs().maxCoeff() < 0.25f &&
              (own.right - known.right).cwiseAbs().maxCoeff() < 0.25f,
          std::format("other lenses:\n{}\n{}", (std::stringstream() << own.left).str(),
                      (std::stringstream() << own.right).str()));
}

// Somebody looks through lenses that let some of the wrong light through.
void test_ghosts()
{
    std::cout << "stereo: ghosts\n";
    const Vector3f bright{0.2126f, 0.7152f, 0.0722f};
    for (const float gamma : {2.2f, 2.5f})
    {
        const float left_leak = 0.08f, right_leak = 0.2f;
        const auto mix_with = [&](float remove, float lift) {
            return make_mix({.glasses = Glasses::RedCyan,
                             .method = ColorMethod::Gray,
                             .calibration = {.left_leak = remove * left_leak,
                                             .right_leak = remove * right_leak,
                                             .lift_black = lift},
                             .gamma = gamma});
        };
        // How much the brightness for an eye changes with what the other one sees, at most.
        const auto ghost = [&](const Mix& mix, bool left_eye) {
            float most = 0.0f;
            for (const float own : {0.0f, 0.3f, 1.0f})
            {
                float lo = 1e9f, hi = -1e9f;
                for (const float other : {0.0f, 0.4f, 0.8f, 1.0f})
                {
                    const Vector3f a = Vector3f::Constant(left_eye ? own : other);
                    const Vector3f b = Vector3f::Constant(left_eye ? other : own);
                    const Vector3f shown = mix(a, b).array().pow(gamma); // (about what a display does)
                    const float cyan = (bright.y() * shown.y() + bright.z() * shown.z()) / (bright.y() + bright.z());
                    const float seen = left_eye ? shown.x() + left_leak * cyan : cyan + right_leak * shown.x();
                    lo = std::min(lo, seen);
                    hi = std::max(hi, seen);
                }
                most = std::max(most, hi - lo);
            }
            return most;
        };
        for (const bool left_eye : {true, false})
        {
            const float leak = left_eye ? left_leak : right_leak;
            const float before = ghost(mix_with(0.0f, 0.0f), left_eye), after = ghost(mix_with(1.0f, 1.0f), left_eye);
            check(std::abs(before - leak) < 0.03f, std::format("ghosts are there at first: {}", before));
            check(after < 0.12f * leak, std::format("and gone after the calibration: {}, {} at first", after, before));
        }
    }
}

Frustum random_view()
{
    Frustum f;
    f.eye = Vector3d(uniform(-5.0f, 5.0f), uniform(-5.0f, 5.0f), uniform(-5.0f, 5.0f));
    f.orientation =
        Eigen::Quaternionf(uniform(-1.0f, 1.0f), uniform(-1.0f, 1.0f), uniform(-1.0f, 1.0f), uniform(0.1f, 1.0f))
            .normalized();
    f.half = {uniform(0.3f, 1.2f), uniform(0.3f, 1.0f)};
    f.center = {uniform(-0.3f, 0.3f), uniform(-0.3f, 0.3f)};
    f.z_near = 0.01f;
    f.z_far = 1000.0f;
    return f;
}

Vector2f to_image(const Frustum& f, const Vector3f& p) // -1..1, y down
{
    const Eigen::Vector4f c = f.projection_matrix() * f.view_matrix() * p.homogeneous();
    return c.head<2>() / c.w();
}

void test_eyes()
{
    std::cout << "stereo: eyes\n";
    float worst_screen = 0.0f, worst_parallax = 0.0f, worst_height = 0.0f, worst_pair = 0.0f;
    for (int i = 0; i < 300; ++i)
    {
        const Frustum middle = random_view();
        const EyePair pair{.distance = uniform(0.01f, 0.3f), .screen = uniform(1.0f, 5.0f)};
        const bool tilted = i % 2 == 1;
        const Vector3f across = tilted ? Vector3f(1.0f, uniform(-0.5f, 0.5f), uniform(-0.5f, 0.5f)).normalized()
                                       : Vector3f(Vector3f::UnitX());
        const std::array eyes{eye_of(middle, pair, -1.0f, across), eye_of(middle, pair, 1.0f, across)};
        const Vector2f at(uniform(-0.9f, 0.9f), uniform(-0.9f, 0.9f));
        const auto point = [&](float depth) -> Vector3f {
            return middle.eye.cast<float>() + depth * middle.ray_direction(at);
        };
        for (const Frustum& eye : eyes)
        {
            worst_screen = std::max(worst_screen, (to_image(eye, point(pair.screen)) - at).norm());
        }
        const float depth = uniform(0.8f, 20.0f);
        const Vector2f apart = to_image(eyes[1], point(depth)) - to_image(eyes[0], point(depth));
        if (!tilted)
        {
            worst_parallax = std::max(worst_parallax, std::abs(0.5f * apart.x() - pair.parallax(depth, middle)));
            worst_height = std::max(worst_height, std::abs(apart.y()));
        }

        // Pictures that were made for a headset, as one: what is at the depth of the screen is in one place.
        std::array<Frustum, 2> headset{middle, middle};
        headset[0].center = {-0.21f, 0.05f};
        headset[1].center = {0.21f, 0.05f};
        headset[0].half = headset[1].half = {1.05f, 0.95f};
        headset[0].eye -= (middle.orientation * Vector3f(0.5f * pair.distance, 0.0f, 0.0f)).cast<double>();
        headset[1].eye += (middle.orientation * Vector3f(0.5f * pair.distance, 0.0f, 0.0f)).cast<double>();
        const float aspect = uniform(0.6f, 2.4f);
        const CommonPicture common = common_picture(headset, pair.screen, aspect);
        const Vector3f there = common.middle.eye.cast<float>() + pair.screen * common.middle.ray_direction(at);
        for (size_t k = 0; k < 2; ++k)
        {
            const Vector2f place = common.places[k].scale.cwiseProduct(at) + common.places[k].offset;
            worst_pair = std::max(worst_pair, (to_image(headset[k], there) - place).norm());
        }
        check(std::abs(common.middle.half.x() / common.middle.half.y() - aspect) < 1e-3f, "the shape of the window");
    }
    check(worst_screen < 2e-3f, std::format("on the screen, both see things in one place: {}", worst_screen));
    check(worst_parallax < 1e-3f && worst_height < 1e-3f,
          std::format("elsewhere only to the side: {}, {}", worst_parallax, worst_height));
    check(worst_pair < 2e-3f, std::format("a headset's pictures as one: {}", worst_pair));
    check(EyePair{0.1f, 2.0f}.parallax(1.0f, random_view()) < 0.0f &&
              EyePair{0.1f, 2.0f}.parallax(3.0f, random_view()) > 0.0f,
          "near things are in front of the screen");

    // How far apart.
    const DepthSettings usual;
    const DepthRange deep{.near = 2.0f, .far = 6.0f};
    Frustum view = random_view();
    view.half = {0.7f, 0.4f};
    const EyePair pair = choose_eyes(view, 300.0f, deep, usual);
    const float front = pair.parallax(deep.near, view), back = pair.parallax(deep.far, view);
    check(std::abs(back - front - usual.most_depth) < 1e-4f &&
              std::abs(-front - usual.in_front * usual.most_depth) < 1e-4f,
          std::format("a deep scene fits: {} to {}", front, back));
    const DepthRange flat{.near = 3.0f, .far = 3.001f};
    const EyePair natural = choose_eyes(view, 300.0f, flat, usual);
    const float scene_height = 2.0f * view.half.y() * natural.screen;
    check(std::abs(natural.distance / scene_height - 63.0f / 300.0f) < 1e-3f, "never further apart than real eyes");
    DepthSettings by_hand = usual;
    by_hand.limited = false;
    by_hand.eye_distance = 20.0f;
    const EyePair set = choose_eyes(view, 300.0f, deep, by_hand);
    check(std::abs(set.distance / (2.0f * view.half.y() * set.screen) - 20.0f / 300.0f) < 1e-4f, "or as set by hand");
    const EyePair window = choose_eyes(view, 300.0f, deep, usual, 1.5f);
    check(window.screen == 1.5f && window.parallax(deep.far, view) < usual.most_depth + 1e-4f,
          "a window stays where it is");

    // While the view moves.
    const float picture = 300.0f, frame = 0.016f;
    SteadyDepths depths;
    check(depths.update(view, deep, frame) && depths.range().near == deep.near, "at first the depth is there at once");
    const EyePair before = choose_eyes(view, picture, depths.range(), usual);
    const Vector3f on_screen = view.eye.cast<float>() + before.screen * view.ray_direction({0.0f, 0.0f});
    const float step = 0.1f * before.screen;
    view.eye += (step * view.forward()).cast<double>();
    const bool there = depths.update(view, {deep.near - step, deep.far - step}, frame);
    const EyePair zoomed = choose_eyes(view, picture, depths.range(), usual);
    const float spot = (on_screen - view.eye.cast<float>()).dot(view.forward());
    check(there && std::abs(zoomed.parallax(spot, view)) < 1.5e-3f,
          std::format("zooming: no glide, and what was on the screen stays there: {}", zoomed.parallax(spot, view)));

    const DepthRange nearer{.near = 0.4f * depths.range().near, .far = depths.range().far};
    int steps = 0;
    float last = depths.range().near;
    bool steady = true;
    while (!depths.update(view, nearer, frame) && steps < 1000)
    {
        steady = steady && depths.range().near < last && depths.range().near > nearer.near;
        last = depths.range().near;
        ++steps;
    }
    check(steady && steps > 10 && steps < 100 && depths.range().near == nearer.near,
          std::format("something comes into view: the depth glides: {}", steps));

    view.eye += (2.0f * nearer.near * view.forward()).cast<double>(); // past the nearest thing
    const DepthRange rest{.near = 0.5f * nearer.far, .far = nearer.far - 2.0f * nearer.near};
    steps = 0;
    steady = true;
    while (!depths.update(view, rest, frame) && steps < 1000)
    {
        steady = steady && depths.range().near > 0.0f && depths.range().near <= depths.range().far;
        ++steps;
    }
    check(steady && steps < 100, std::format("past the nearest thing: {}", steps));
    check(depths.update(view, {50.0f, 60.0f}, frame) && depths.range().far == 60.0f, "another scene: at once");
}

// Zooming brings things out through the display.
void test_closer()
{
    std::cout << "stereo: coming closer\n";
    const DepthSettings usual;
    Camera camera;
    camera.set_scene_bounds(Vector3f(1.0f, 2.0f, 3.0f), 2.0f);
    camera.set_aspect(1.6f);
    camera.fit(false);
    const auto visible = [&] { // all of a ball
        const float middle = (camera.scene_center - camera.eye()).dot(camera.forward());
        return DepthRange{std::max(middle - 2.0f, 0.1f), middle + 2.0f};
    };
    const auto eyes = [&](float closer) {
        const DepthRange range = visible();
        return choose_eyes(camera.frustum(1.6f), 300.0f, range, usual, choose_screen(range, usual.in_front, closer));
    };
    const auto nearest = [&] { return eyes(camera.closer()).parallax(visible().near, camera.frustum(1.6f)); };
    const auto farthest = [&] { return eyes(camera.closer()).parallax(visible().far, camera.frustum(1.6f)); };
    check(camera.closer() == 0.0f && std::abs(nearest() + usual.in_front * usual.most_depth) < 1e-4f,
          std::format("framed: as set, {}", nearest()));
    const float display = eyes(0.0f).screen;
    float last = nearest();
    bool nearer = true, limited = true, stays = true;
    for (int i = 0; i < 12; ++i)
    {
        camera.zoom(0.5f);
        nearer = nearer && nearest() < last;
        limited = limited && nearest() > -usual.most_depth - 1e-4f && farthest() < usual.most_depth + 1e-4f;
        stays = stays && std::abs(eyes(camera.closer()).screen - display) < 1e-3f * display;
        last = nearest();
    }
    check(nearer && limited && last < -0.8f * usual.most_depth, std::format("closer with every step: {}", last));
    check(stays, "the display stays at the same distance");
    const float in_front = eyes(0.0f).parallax(visible().near, camera.frustum(1.6f));
    check(std::abs(in_front + usual.in_front * usual.most_depth) < 1e-4f, "or not, if that is switched off");
    camera.zoom(60.0f);
    check(std::abs(farthest()) < 1e-4f && nearest() > -usual.most_depth - 1e-4f, "very close: all of it is in front");
    camera.zoom(-80.0f);
    check(std::abs(nearest()) < 1e-4f && farthest() > 0.0f, "far away: all of it is behind");
    camera.fit(false);
    check(camera.closer() == 0.0f, "framed again");

    // What that is for the people.
    check(std::abs(*seen_behind(-63.0f, 63.0f, 650.0f) + 325.0f) < 0.01f && *seen_behind(0.0f, 63.0f, 650.0f) == 0.0f,
          "eyes that cross halfway to the display");
    check(std::abs(*seen_behind(31.5f, 63.0f, 650.0f) - 650.0f) < 0.01f && !seen_behind(63.0f, 63.0f, 650.0f),
          "as far behind the display, and endlessly far");
}

void test_field_of_view()
{
    std::cout << "stereo: field of view\n";
    constexpr float degree = std::numbers::pi_v<float> / 180.0f;
    check(std::abs(seen_angle(336.0f, 650.0f) / degree - 29.0f) < 0.1f, "a usual display from a usual place");
    Camera camera;
    camera.set_scene_bounds(Vector3f(1.0f, 2.0f, 3.0f), 2.0f);
    camera.set_aspect(1.6f);
    camera.fit(false);
    for (const float angle : {10.0f, 29.0f, 90.0f})
    {
        Camera other = camera;
        other.set_field_of_view(angle * degree);
        Camera fitted = other;
        fitted.fit(false);
        check(std::abs(other.distance / fitted.distance - 1.0f) < 1e-4f && std::abs(other.closer()) < 1e-3f,
              std::format("{} degrees: still framed", angle));
        other.set_field_of_view(camera.fov_y);
        check(std::abs(other.distance / camera.distance - 1.0f) < 1e-4f, "and back");

        Camera zoomed = camera;
        zoomed.zoom(5.0f);
        const float height = zoomed.view_height(), share = zoomed.closer() / zoomed.distance;
        zoomed.set_field_of_view(angle * degree);
        check(std::abs(zoomed.view_height() / height - 1.0f) < 1e-4f && zoomed.fov_y == angle * degree,
              std::format("{} degrees: the middle is as large as before", angle));
        check(std::abs(zoomed.closer() / zoomed.distance - share) < 1e-3f, "and as much closer");
        Camera follows = camera;
        follows.go_to(zoomed);
        check(std::abs(follows.view_height() / height - 1.0f) < 1e-4f && follows.fov_y == camera.fov_y &&
                  std::abs(follows.closer() / follows.distance - share) < 1e-3f,
              "a camera with another field of view goes there");
    }
    // In the middle of a flight.
    camera.zoom(8.0f);
    camera.fit(/*animate=*/true);
    camera.update(0.1f);
    const float height = camera.view_height();
    camera.set_field_of_view(20.0f * degree);
    camera.update(0.0f);
    check(camera.animating() && std::abs(camera.view_height() / height - 1.0f) < 0.12f, "nothing jumps in a flight");
    camera.update(10.0f);
    Camera fitted = camera;
    fitted.fit(false);
    check(std::abs(camera.distance / fitted.distance - 1.0f) < 1e-3f, "and it arrives");
}

void test_settings()
{
    std::cout << "stereo: settings\n";
    StereoSettings s;
    s.glasses = Glasses::GreenMagenta;
    s.own_lenses.left = {0.9f, 0.6f, 0.1f};
    s.swap_eyes = true;
    s.method = ColorMethod::HalfColor;
    s.saturation = 0.7f;
    s.field_of_view = 28.5f;
    s.depth = {.eye_distance = 58.0f, .limited = false, .most_depth = 0.04f, .in_front = 0.6f, .comes_closer = false};
    DisplayCalibration c = s.calibration("TV = \"big\"");
    c.gamma = 2.45f;
    c.width = 1430.0f;
    c.with(Glasses::GreenMagenta) = {.left_leak = 0.13f, .right_leak = 0.04f, .lift_black = 0.5f, .balance = -0.2f};
    s.set_calibration(c);
    s.set_calibration({.display = "as usual"});
    check(s.displays.size() == 1, "only displays that differ are kept");
    check(stereo_settings_from_text(to_text(s)) == s, "settings survive a round trip through the file");
    check(s.mix("TV = \"big\"").always.norm() > 0.0f && s.mix("another").always.norm() == 0.0f,
          "every display has its own calibration");
    check(stereo_settings_from_text("glasses=99\nmost_depth=-3\nin_front=nan\n").depth.most_depth == 0.0f,
          "bad values are limited");
    check(stereo_settings_from_text("field_of_view=500\n").field_of_view == most_field_of_view, "also the angle");
    c = {.display = c.display};
    s.set_calibration(c);
    check(s.displays.empty(), "back to the usual one");
}

} // namespace

void test_stereo()
{
    test_colors();
    test_ghosts();
    test_eyes();
    test_closer();
    test_field_of_view();
    test_settings();
}

void test_stereo_rendering(const VulkanContext& ctx, const std::filesystem::path& out_dir)
{
    std::cout << "stereo: pictures\n";
    constexpr uint32_t width = 480, height = 300;
    ImageFrame frame(ctx);
    ImGuiLayer imgui(ctx, frame.render_pass());
    Scene scene(ctx);
    scene.add_mesh("ball", proc::gen::uv_sphere(48, 24));
    View view;
    view.settings.background = {0.2f, 0.25f, 0.3f, 1.0f};
    const auto bounds = scene.bounds_or_all(&view);
    check(bounds.has_value(), "a scene");
    view.camera.set_scene_bounds(bounds->first, bounds->second);
    view.camera.set_aspect(float(width) / float(height));
    view.camera.fit(false);
    ViewDrawLists lists = scene.draw_lists(view, {});

    const Frustum middle = view.camera.frustum(float(width) / float(height));
    const std::optional<DepthRange> visible = visible_depths(middle, lists.items, 1.0f);
    const float center = (bounds->first.cast<double>() - middle.eye).cast<float>().dot(middle.forward());
    check(visible && std::abs(visible->near - (center - 1.0f)) < 0.05f && visible->far < center + 0.05f &&
              visible->far > center - 0.7f,
          visible ? std::format("depths of a ball: {} to {}, its center {}", visible->near, visible->far, center)
                  : std::string("no depths"));
    check(!visible_depths(middle, {}, 1.0f), "nothing: no depths");

    ViewportRenderer left(ctx), alone(ctx);
    left.resize(width, height);
    alone.resize(width, height);
    StereoPicture both(ctx, VK_SAMPLE_COUNT_4_BIT);
    both.resize(left);
    const EyePair pair = choose_eyes(middle, 300.0f, *visible, {.most_depth = 0.05f});
    const std::array eyes{eye_of(middle, pair, -1.0f), eye_of(middle, pair, 1.0f)};
    const auto read = [&](VkImage image) {
        return read_image(ctx, image, width, height, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    };
    const auto save = [&](const std::string& name, const RgbaImage& image) {
        if (!out_dir.empty())
        {
            write_png(out_dir / ("stereo_" + name + ".png"), image.width, image.height, image.rgba);
        }
    };
    const auto draw = [&](const Frustum& eye) {
        RoomItems room;
        room.between_eyes = middle.eye.cast<float>();
        ctx.immediate_submit([&](VkCommandBuffer cb) {
            alone.record(cb, eye, lists.items, lists.glyphs, lists.highlight, view.settings, lists.marks, room);
        });
        return read(alone.image());
    };
    const auto color = [](const RgbaImage& image, size_t pixel) -> Vector3f {
        return Vector3f(image.rgba[4 * pixel], image.rgba[4 * pixel + 1], image.rgba[4 * pixel + 2]) / 255.0f;
    };
    // At most, over all pixels.
    const auto differs = [&](const RgbaImage& a, const std::function<Vector3f(size_t)>& b) {
        float most = 0.0f;
        for (size_t p = 0; p < size_t(width) * height; ++p)
        {
            most = std::max(most, (color(a, p) - b(p)).cwiseAbs().maxCoeff());
        }
        return most;
    };

    for (const float opacity : {1.0f, 0.5f})
    {
        view.settings.surface_opacity = opacity;
        const RgbaImage left_alone = draw(eyes[0]), right_alone = draw(eyes[1]);
        check(left_alone.rgba != right_alone.rgba, "the eyes see different pictures");
        for (const Glasses glasses : all_glasses)
        {
            StereoSettings settings{.glasses = glasses};
            DisplayCalibration calibration;
            calibration.gamma = 2.4f;
            calibration.with(glasses).lift_black = 0.4f;
            settings.set_calibration(calibration);
            const Mix mix = settings.mix("");
            ctx.immediate_submit([&](VkCommandBuffer cb) {
                both.record(cb, left, middle, eyes, lists.items, lists.glyphs, lists.highlight, view.settings,
                            lists.marks, {}, mix);
            });
            const RgbaImage image = read(both.image());
            const float most =
                differs(image, [&](size_t p) { return mix(color(left_alone, p), color(right_alone, p)); });
            check(most < 2.6f / 255.0f, std::format("both pictures mixed as computed: {} / 255 off", 255.0f * most));
            save(std::format("{}_{}", int(glasses), opacity < 1.0f ? "transparent" : "opaque"), image);
        }
    }
    view.settings.surface_opacity = 1.0f;

    // Pictures that are there already, once as they are, and once made for the eyes of a headset.
    const Mix mix = StereoSettings{}.mix("");
    const auto as_pair = [&](const std::array<Frustum, 2>& frusta, const std::array<PicturePlace, 2>& places) {
        ViewportRenderer other(ctx);
        other.resize(width, height);
        ctx.immediate_submit([&](VkCommandBuffer cb) {
            const RoomItems room{.between_eyes = middle.eye.cast<float>()};
            left.record(cb, frusta[0], lists.items, {}, {}, view.settings, {}, room);
            other.record(cb, frusta[1], lists.items, {}, {}, view.settings, {}, room);
            static uint64_t number = 0;
            ++number;
            both.record_pair(cb, {.images = {left.view(), other.view()}, .numbers = {number, number}, .eyes = frusta},
                             places, mix);
        });
        return read(both.image());
    };
    const RgbaImage a = draw(eyes[0]), b = draw(eyes[1]);
    const float same = differs(as_pair(eyes, {}), [&](size_t p) { return mix(color(a, p), color(b, p)); });
    check(same < 2.6f / 255.0f, std::format("pictures from elsewhere: {} / 255 off", 255.0f * same));

    std::array<Frustum, 2> headset{middle, middle};
    for (size_t i = 0; i < 2; ++i)
    {
        const float side = i == 0 ? -1.0f : 1.0f;
        headset[i].eye += (middle.orientation * Vector3f(0.5f * side * pair.distance, 0.0f, 0.0f)).cast<double>();
        headset[i].center = {0.2f * side, 0.05f};
        headset[i].half = {1.0f, 0.9f};
    }
    const CommonPicture common = common_picture(headset, pair.screen, float(width) / float(height));
    const RgbaImage from_headset = as_pair(headset, common.places);
    save("headset", from_headset);
    // The same, drawn for this view.
    const RgbaImage c = draw(eye_of(common.middle, pair, -1.0f)), d = draw(eye_of(common.middle, pair, 1.0f));
    double sum = 0.0;
    size_t shown = 0;
    for (uint32_t y = 0; y < height; ++y)
    {
        for (uint32_t x = 0; x < width; ++x)
        {
            const size_t p = size_t(y) * width + x;
            const Vector2f at(2.0f * (float(x) + 0.5f) / float(width) - 1.0f,
                              2.0f * (float(y) + 0.5f) / float(height) - 1.0f);
            const bool inside = std::all_of(common.places.begin(), common.places.end(), [&](const PicturePlace& place) {
                return (place.scale.cwiseProduct(at) + place.offset).cwiseAbs().maxCoeff() < 0.99f;
            });
            if (inside)
            {
                sum += (color(from_headset, p) - mix(color(c, p), color(d, p))).cwiseAbs().mean();
                ++shown;
            }
        }
    }
    check(shown > width * height / 3 && sum / double(shown) < 0.02,
          std::format("a headset's pictures as one: {} off on average, {} pixels", sum / double(shown), shown));

    using Test = StereoPicture::Test;
    const std::array<std::pair<const char*, Test>, 6> tests{{{"test_which_eye", Test::WhichEye},
                                                             {"test_ghosts_left", Test::GhostsLeft},
                                                             {"test_ghosts_right", Test::GhostsRight},
                                                             {"test_balance", Test::Balance},
                                                             {"test_curve", Test::Curve},
                                                             {"test_depth", Test::Depth}}};
    for (const auto& [name, test] : tests)
    {
        ctx.immediate_submit([&](VkCommandBuffer cb) { both.record_test(cb, test, 0.03f, mix); });
        const RgbaImage image = read(both.image());
        save(name, image);
        const auto at = [&](float x, float y) {
            return color(image, size_t(y * float(height)) * width + size_t(x * float(width)));
        };
        if (test == Test::WhichEye)
        {
            check(at(0.25f, 0.5f).x() > 0.8f && at(0.25f, 0.5f).y() < 0.4f, "the circle is red, for the left eye");
            check(at(0.75f, 0.5f).y() > 0.8f && at(0.75f, 0.5f).x() < 0.4f, "the square is cyan, for the right eye");
        }
        else if (test == Test::Curve)
        {
            const auto gray = at(0.25f, 0.5f), first = at(0.5f, 0.5f);
            const auto second = color(image, (height / 2 + 1) * width + width / 2);
            check(std::abs(gray.x() - 0.7354f) < 0.01f && std::abs(first.x() - second.x()) > 0.99f,
                  "lines and the gray that is half as bright");
        }
    }
    ctx.wait_idle();
}

#include "parallax_test.hpp"

#include "check.hpp"
#include "core/generators/surface_generators.hpp"
#include "immersive/parallax/eye_filter.hpp"
#include "immersive/parallax/parallax_controller.hpp"
#include "immersive/parallax/window_box.hpp"
#include "offscreen/offscreen_renderer.hpp"
#include "picking/ray_picker.hpp"
#include "platform/displays.hpp"
#include "render/png.hpp"
#include "scene/scene.hpp"
#include "tracking/face_models.hpp"
#include "tracking/head_pose.hpp"
#include "ui/imgui_layer.hpp"
#include "vulkan/image_frame.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <format>
#include <iostream>
#include <numbers>
#include <random>
#include <thread>
#include <vector>

using namespace mesh_tools;
using namespace mesh_tools::viewer;
using Eigen::Vector2f;
using Eigen::Vector3f;

namespace
{

std::mt19937 g_random(1); // the same numbers in every run

float uniform(float lo, float hi)
{
    return std::uniform_real_distribution<float>(lo, hi)(g_random);
}
Vector3f random_vector(float size)
{
    return {uniform(-size, size), uniform(-size, size), uniform(-size, size)};
}

// Where a point of the scene appears in the image: x right, y down, -1..1, and its depth 0..1.
Vector3f to_image(const Camera& camera, float aspect, const Vector3f& p)
{
    const Eigen::Vector4f c = camera.view_projection(aspect) * p.homogeneous();
    return c.head<3>() / c.w();
}

Camera random_camera(float aspect)
{
    Camera c;
    c.set_scene_bounds(random_vector(5.0f), uniform(0.5f, 3.0f));
    c.set_aspect(aspect);
    c.fit(false);
    c.orbit(uniform(-500.0f, 500.0f), uniform(-300.0f, 300.0f));
    c.zoom(uniform(-3.0f, 3.0f));
    c.pan(uniform(-100.0f, 100.0f), uniform(-100.0f, 100.0f), 800.0f);
    c.update(10.0f); // (no animation left)
    return c;
}

void test_views()
{
    std::cout << "parallax: views through a window\n";
    float worst_neutral = 0.0f, worst_fixed = 0.0f, worst_ray = 0.0f;
    bool inside = true;
    for (int i = 0; i < 200; ++i)
    {
        const float aspect = uniform(0.5f, 2.5f);
        Camera camera = random_camera(aspect);
        // the usual view, described as a window, is the same view
        Camera neutral = camera;
        neutral.window = parallax::neutral_window(camera);
        const Vector3f p = camera.scene_center + random_vector(0.5f) * camera.scene_radius;
        worst_neutral =
            std::max(worst_neutral, (to_image(camera, aspect, p) - to_image(neutral, aspect, p)).head<2>().norm());

        // wherever the eye is, points in the window stay where they are in the image
        camera.window = WindowView{.eye = {uniform(-3.0f, 3.0f), uniform(-2.0f, 2.0f), uniform(0.7f, 4.0f)},
                                   .depth = uniform(-0.3f, 1.0f),
                                   .scale = uniform(0.5f, 1.0f)};
        const Vector2f at(uniform(-1.0f, 1.0f), uniform(-1.0f, 1.0f));
        const float h = 0.5f * camera.window->scale * camera.view_height();
        const Vector3f in_window =
            camera.window_center() + camera.right() * (at.x() * h * aspect) - camera.up() * (at.y() * h);
        worst_fixed = std::max(worst_fixed, (to_image(camera, aspect, in_window).head<2>() - at).norm());

        // rays go through the points they are cast for
        const Frustum f = camera.frustum(aspect);
        const Vector3f far = f.eye.cast<float>() + 7.0f * f.ray_direction(at);
        worst_ray = std::max(worst_ray, (to_image(camera, aspect, far).head<2>() - at).norm());

        // nothing of the scene is cut off by the near and far planes (unless the eye is inside of it)
        const auto [near, far_plane] = camera.clip_planes();
        const float depth = (camera.scene_center - camera.eye()).dot(camera.forward());
        inside = inside && far_plane >= depth + camera.scene_radius &&
                 (near <= depth - camera.scene_radius || near <= 1.01e-3f * far_plane);
    }
    check(worst_neutral < 1e-3f, std::format("the usual view as a window: {}", worst_neutral));
    check(worst_fixed < 1e-3f, std::format("points in the window stay for every eye: {}", worst_fixed));
    check(worst_ray < 1e-3f, std::format("rays and projection agree: {}", worst_ray));
    check(inside, "near and far planes contain the scene");

    Camera camera = random_camera(1.5f);
    camera.window = WindowView{.eye = {0.4f, 0.2f, 2.0f}, .depth = 0.5f, .scale = 0.8f};
    const Eigen::Matrix4f box = parallax::window_box_model(camera, 1.5f);
    const Vector3f corner = to_image(camera, 1.5f, (box * Eigen::Vector4f(0.5f, 0.5f, 0.0f, 1.0f)).head<3>());
    check((corner.head<2>() - Vector2f(1.0f, -1.0f)).norm() < 1e-3f, "the box starts at the edges of the window");
    for (const WireVertex& v : parallax::window_box_lines())
    {
        const Eigen::Vector4f p(v.position[0], v.position[1], v.position[2], 1.0f);
        const float z = to_image(camera, 1.5f, (box * p).head<3>()).z();
        check(z > 0.0f && z < 1.0f, "the box is between the near and far planes");
    }
}

void test_room()
{
    std::cout << "parallax: displays and camera in the room\n";
    using namespace parallax;
    // Two displays show one scene: a point of it lies on the line from the eye through its image, on both.
    ParallaxController p;
    p.main_display.size = {590.0f, 334.0f};
    p.settings.outputs.resize(2);
    p.settings.outputs[0].pose = {
        .size = {1200.0f, 680.0f}, .center = {-1000.0f, 300.0f, 250.0f}, .yaw = 40.0f, .pitch = -5.0f};
    p.settings.outputs[1].pose = {.size = {520.0f, 320.0f}, .center = {580.0f, 0.0f, 100.0f}, .yaw = -25.0f};
    p.settings.outputs[0].continue_scene = p.settings.outputs[1].continue_scene = true;
    p.settings.behind = 0.4f;
    const ViewRect main_rect{.center = {40.0f, -10.0f}, .size = {400.0f, 280.0f}};
    const float main_aspect = main_rect.size.x() / main_rect.size.y();
    float worst = 0.0f;
    p.fixed_eye = Vector3f(120.0f, 260.0f, 700.0f);
    p.set_enabled(true);
    p.update(1.0, 0.016f);
    for (int i = 0; i < 100; ++i)
    {
        Camera main = random_camera(main_aspect);
        main.window = p.main_window(main, main_rect);
        // a point behind the main display, in the room and in the scene
        const Vector3f room(uniform(-1500.0f, 1500.0f), uniform(-500.0f, 500.0f), uniform(-900.0f, -400.0f));
        const float scene_per_mm = main.window->scale * main.view_height() / main_rect.size.y();
        const Vector3f from_window = room - Vector3f(main_rect.center.x(), main_rect.center.y(), 0.0f);
        const Vector3f point = main.window_center() + main.orientation * from_window * scene_per_mm;
        const auto miss = [&](const Camera& camera, const DisplayPose& display, const ViewRect& rect) {
            const Vector3f image = to_image(camera, rect.size.x() / rect.size.y(), point);
            const Vector3f on_display(rect.center.x() + 0.5f * image.x() * rect.size.x(),
                                      rect.center.y() - 0.5f * image.y() * rect.size.y(), 0.0f);
            const Vector3f seen = (display.center + display.rotation() * on_display - *p.fixed_eye).normalized();
            return (seen - (room - *p.fixed_eye).normalized()).norm();
        };
        worst = std::max(worst, miss(main, p.main_display, main_rect));
        for (size_t k = 0; k < 2; ++k)
        {
            const DisplayPose& pose = p.settings.outputs[k].pose;
            worst = std::max(worst, miss(p.output_camera(k, main, main_rect), pose, {.size = pose.size}));
        }
    }
    check(worst < 2e-3f, std::format("all displays show one scene in the room: {} rad off", worst));

    check(p.seen_distance() == 700.0f, "how far away the eyes are");
    p.fixed_eye.reset();
    p.set_enabled(false);
    p.update(1.1, 0.016f);
    check(!p.seen_distance(), "unknown without the parallax view");

    float round_trip = 0.0f, aimed = 0.0f;
    for (int i = 0; i < 100; ++i)
    {
        CameraMount truth{.offset = random_vector(200.0f),
                          .tilt = uniform(-40.0f, 40.0f),
                          .yaw = uniform(-60.0f, 60.0f),
                          .roll = uniform(-20.0f, 20.0f)};
        const Vector3f q = random_vector(800.0f);
        round_trip =
            std::max(round_trip, (truth.to_camera(truth.to_room(q, p.main_display), p.main_display) - q).norm());
        const Vector3f straight = truth.position(p.main_display) + Vector3f(0.0f, 0.0f, uniform(300.0f, 1500.0f));
        CameraMount guess = truth;
        guess.tilt = guess.yaw = 0.0f;
        guess.aim_from_level_eyes(truth.to_camera(straight, p.main_display));
        aimed = std::max(aimed, (guess.rotation() - truth.rotation()).norm());
    }
    check(round_trip < 1e-2f, std::format("room -> camera -> room: {} mm", round_trip));
    check(aimed < 1e-3f, std::format("the camera's direction from eyes straight ahead: {}", aimed));

    CameraMount up{.tilt = 10.0f};
    check(up.to_room({0.0f, 0.0f, 1000.0f}, p.main_display).y() > up.position(p.main_display).y() + 100.0f,
          "tilt > 0: the camera looks up");
    check(CameraMount{}.to_room({100.0f, 0.0f, 1000.0f}, p.main_display).x() < 0.0f,
          "right in the camera's image is left of the viewer");
}

void test_settings()
{
    std::cout << "parallax: settings, display sizes\n";
    using namespace parallax;
    ParallaxSettings s;
    s.motion = 1.7f;
    s.centered_at_rest = true;
    s.viewer = ViewerChoice::Facing;
    s.camera.source = "/dev/video=2";
    s.camera.quarter_turns = 3;
    s.tracker.camera_fov = 61.3f;
    s.mount.tilt = -4.25f;
    s.outputs.resize(2);
    s.outputs[1].display = "TV (2)";
    s.outputs[1].open = true;
    s.outputs[1].continue_scene = true;
    s.outputs[1].pose.center = {600.0f, 0.5f, -3.0f};
    s.auto_latency = false;
    s.latency_ms = 33.0f;
    check(parallax_settings_from_text(to_text(s)) == s, "settings are the same after saving and loading");
    check(parallax_settings_from_text("latency_ms=45\n").auto_latency, "older files: looks ahead as far as is right");
    // The slower the camera, the further ahead.
    check(std::abs(automatic_latency_ms(1000.0f / 30.0f) - 7.0f) < 0.1f &&
              std::abs(automatic_latency_ms(1000.0f / 60.0f) - 7.0f) < 0.1f &&
              std::abs(automatic_latency_ms(1000.0f / 15.0f) - 45.0f) < 0.1f,
          "how far it looks ahead at 60, 30 and 15 images per second");
    float previous = 0.0f;
    bool rises = true;
    for (float interval = 5.0f; interval < 1000.0f; interval *= 1.1f)
    {
        const float ahead = automatic_latency_ms(interval);
        rises = rises && ahead >= previous && ahead <= 100.0f;
        previous = ahead;
    }
    check(rises, "never less for a slower camera, nor too much");
    check(parallax_settings_from_text("motion=nan\nmotion\n=\nrelief=99\nviewer=77\noutputs=-4\nfoo=1\n").relief <=
                  5.0f &&
              parallax_settings_from_text("motion=nan").motion == ParallaxSettings{}.motion,
          "broken settings files do no harm");

    std::vector<unsigned char> edid(128, 0);
    const unsigned char header[] = {0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0};
    std::copy(std::begin(header), std::end(header), edid.begin());
    edid[21] = 60; // cm
    edid[22] = 34;
    unsigned char* timing = &edid[54]; // 2560 x 1440, 597 x 336 mm
    timing[0] = 1;
    timing[2] = 2560 & 0xff;
    timing[4] = (2560 >> 8) << 4;
    timing[5] = 1440 & 0xff;
    timing[7] = (1440 >> 8) << 4;
    timing[12] = 597 & 0xff;
    timing[13] = 336 & 0xff;
    timing[14] = static_cast<unsigned char>(((597 >> 8) << 4) | (336 >> 8));
    unsigned char* name = &edid[72];
    name[3] = 0xfc;
    const std::string text = "TestDisplay\n ";
    std::copy_n(text.begin(), 13, name + 5);
    unsigned sum = 0;
    for (size_t i = 0; i < 127; ++i)
    {
        sum += edid[i];
    }
    edid[127] = static_cast<unsigned char>(256 - sum % 256);
    const auto info = parse_edid(edid);
    check(info && info->name == "TestDisplay" && info->size_mm == Vector2f(597.0f, 336.0f) &&
              info->resolution == Eigen::Vector2i(2560, 1440),
          "EDID: name, size and resolution");
    check(!parse_edid({}) && !parse_edid(std::vector<unsigned char>(128, 0)), "EDID: garbage is refused");
}

void test_filter()
{
    std::cout << "parallax: following the eyes\n";
    std::normal_distribution<float> noise(0.0f, 1.0f);
    // At rest: calmer than the camera; moving: where the eyes are now, not where they were.
    parallax::EyeFilter still, moving;
    float jitter = 0.0f, lag = 0.0f;
    int count = 0;
    for (int i = 0; i < 300; ++i)
    {
        const double t = i / 30.0;
        const Vector3f n(noise(g_random), noise(g_random), 6.0f * noise(g_random));
        still.add(Vector3f(0.0f, 0.0f, 650.0f) + n, t, 1.0f);
        const auto path = [](double time) {
            return Vector3f(static_cast<float>(150.0 * std::sin(2.0 * time)), 0.0f, 650.0f);
        };
        moving.add(path(t) + n, t, 1.0f);
        if (i > 30)
        {
            jitter += still.predict(t + 0.05).head<2>().squaredNorm();
            lag += (moving.predict(t + 0.05) - path(t + 0.05)).head<2>().squaredNorm();
            ++count;
        }
    }
    jitter = std::sqrt(jitter / float(2 * count));
    lag = std::sqrt(lag / float(count));
    check(jitter < 1.2f, std::format("jitter at rest: {:.2f} mm (camera: 1 mm)", jitter));
    check(lag < 6.0f, std::format("error in motion: {:.2f} mm (300 mm/s, 50 ms ahead)", lag));
}

// The controller takes the look ahead from the rate of the camera (here: a recording, as fast as it is told).
void test_automatic_latency()
{
    std::cout << "parallax: looking ahead\n";
    using namespace parallax;
    const std::filesystem::path dir =
        std::filesystem::temp_directory_path() / std::format("mesh_viewer_camera_{:x}", std::random_device{}());
    std::filesystem::create_directories(dir);
    for (int i = 0; i < 3; ++i)
    {
        write_png(dir / std::format("{}.png", i), 64, 48, std::vector<uint8_t>(64 * 48 * 4, 90));
    }
    const auto look_ahead = [&](int fps, bool automatic) {
        ParallaxController controller;
        controller.settings.camera = {.source = dir.string(), .fps = fps};
        controller.settings.auto_latency = automatic;
        controller.settings.latency_ms = 21.0f;
        controller.set_enabled(true);
        const double start = tracking::steady_seconds();
        while (tracking::steady_seconds() < start + 20.0 && (!controller.frame() || controller.frame()->number < 12))
        {
            controller.update(tracking::steady_seconds(), 0.005f);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        check(controller.frame() && controller.frame()->number >= 12, "the recording plays");
        check(!controller.seen_distance(), "nobody in it: no distance");
        return controller.settings.latency_ms;
    };
    const float slow = look_ahead(15, true), fast = look_ahead(30, true), fixed = look_ahead(30, false);
    check(std::abs(slow - 45.0f) < 8.0f, std::format("15 images per second: {:.1f} ms", slow));
    check(fast >= 7.0f && fast < 14.0f, std::format("30 images per second: {:.1f} ms", fast));
    check(fixed == 21.0f, "set by hand, it stays");

    // A tracker that is too slow for the camera does not make the camera slower.
    const auto camera = tracking::open_camera({.source = dir.string(), .fps = 200});
    tracking::Image image;
    double time = 0.0, first = 0.0;
    int images = 0, skipped = 0;
    for (int i = 0; i < 12; ++i)
    {
        while (!camera->read(image, time))
        {
        }
        first = i == 0 ? time : first;
        images += i > 0;
        skipped += i > 0 ? camera->skipped() : 0;
        std::this_thread::sleep_for(std::chrono::milliseconds(22));
    }
    check(skipped > 20 && std::abs((time - first) / (images + skipped) - 0.005) < 1e-6,
          std::format("{} images seen, {} skipped", images, skipped));
    std::filesystem::remove_all(dir);
}

void test_tracking()
{
    std::cout << "parallax: face networks and head pose\n";
    using namespace tracking;
    // Reference: the original networks, run with ONNX Runtime and TensorFlow Lite on this pattern.
    const auto fill = [](nn::Tensor& t, int h, int w, float gain) {
        t.reshape(h, w, 3);
        for (int y = 0; y < h; ++y)
        {
            for (int x = 0; x < w; ++x)
            {
                for (int c = 0; c < 3; ++c)
                {
                    t.pixel(y, x)[c] = gain * float((x * 7 + y * 13 + c * 29 + (x * y) % 31) % 101) / 100.0f;
                }
            }
        }
    };
    const auto sigmoid = [](float v) { return 1.0f / (1.0f + std::exp(-v)); };
    const auto near = [](float a, float b, float tolerance) { return std::abs(a - b) <= tolerance; };
    for (const auto simd : {nn::Simd::Best, nn::Simd::Sse2})
    {
        FaceModels models(simd);
        const std::string name = models.simd_name();
        nn::Network& detector = models.detector();
        fill(detector.input(), 96, 160, 255.0f);
        detector.run();
        const auto element7 = [&](size_t output) {
            const nn::Tensor& t = detector.output(output);
            return t.pixel(0, 7 / t.channels)[7 % t.channels];
        };
        check(near(sigmoid(element7(0)), 0.49027f, 2e-3f) && near(sigmoid(element7(1)), 0.48600f, 2e-3f) &&
                  near(sigmoid(element7(2)), 0.60465f, 2e-3f) && near(element7(6), 0.65115f, 1e-2f) &&
                  near(element7(7), -0.18369f, 1e-2f) && near(element7(8), 1.22864f, 1e-2f) &&
                  near(element7(9), 0.52122f, 1e-2f) && near(element7(10), 0.26718f, 1e-2f) &&
                  near(element7(11), 2.20793f, 1e-2f),
              "face detector: reference values with " + name);
        nn::Network& mesh = models.mesh_network();
        fill(mesh.input(), 192, 192, 1.0f);
        mesh.run();
        const float* points = mesh.output(0).pixel(0, 0);
        check(near(points[0], 95.41f, 0.02f) && near(points[1], 108.72f, 0.02f) && near(points[2], -18.71f, 0.02f) &&
                  near(points[700], 77.07f, 0.02f) && near(points[1403], 12.04f, 0.02f) &&
                  near(mesh.output(1).pixel(0, 0)[0], -5.5388f, 0.01f),
              "face mesh: reference values with " + name);
        const tracking::Image noise{.width = 320, .height = 240, .rgb = std::vector<uint8_t>(320 * 240 * 3, 90)};
        check(models.detect(noise).empty(), "no face in an empty image with " + name);
    }

    // The pose behind the projected points of an average face
    const FaceModels models;
    const Eigen::Matrix3Xf& face = models.canonical_face();
    const auto camera = CameraIntrinsics::from_fov(1280, 720, 62.0f * std::numbers::pi_v<float> / 180.0f);
    float worst_side = 0.0f, worst_depth = 0.0f, worst_angle = 0.0f;
    for (int i = 0; i < 50; ++i)
    {
        HeadPose truth;
        truth.rotation = (Eigen::AngleAxisf(uniform(-0.6f, 0.6f), Vector3f::UnitY()) *
                          Eigen::AngleAxisf(uniform(-0.4f, 0.4f), Vector3f::UnitX()) *
                          Eigen::AngleAxisf(uniform(-0.4f, 0.4f), Vector3f::UnitZ()))
                             .toRotationMatrix();
        const float z = uniform(450.0f, 3000.0f);
        truth.translation = {uniform(-0.3f, 0.3f) * z, uniform(-0.15f, 0.15f) * z, z};
        const Eigen::Matrix3Xf placed = (truth.rotation * face).colwise() + truth.translation;
        FaceMesh mesh;
        const float scale = camera.focal_length / z;
        for (Eigen::Index k = 0; k < placed.cols(); ++k)
        {
            mesh.points.col(k).head<2>() = camera.project(placed.col(k));
            mesh.points(2, k) = (placed(2, k) - z) * scale;
        }
        const auto pose = fit_head_pose(mesh, face, 1.0f, camera);
        if (!pose)
        {
            check(false, "a head pose is found");
            continue;
        }
        const Vector3f off = pose->translation - truth.translation;
        worst_side = std::max(worst_side, off.head<2>().norm() / z);
        worst_depth = std::max(worst_depth, std::abs(off.z()) / z);
        worst_angle = std::max(worst_angle, Eigen::AngleAxisf(pose->rotation.transpose() * truth.rotation).angle());
    }
    check(worst_side < 1e-3f && worst_depth < 5e-3f && worst_angle < 0.02f,
          std::format("head pose: {} sideways, {} depth, {} rad", worst_side, worst_depth, worst_angle));
}

} // namespace

void test_parallax()
{
    test_views();
    test_room();
    test_settings();
    test_filter();
    test_automatic_latency();
    test_tracking();
}

namespace
{

// A smooth line gives the same light wherever it lies between the pixels, so it does not shimmer while it moves.
void test_smooth_lines(const VulkanContext& ctx)
{
    std::cout << "parallax: smooth lines do not shimmer\n";
    constexpr uint32_t size = 64;
    ImageFrame frame(ctx);
    ImGuiLayer imgui(ctx, frame.render_pass());
    ViewportRenderer renderer(ctx);
    renderer.resize(size, size);
    RenderSettings settings;
    Camera camera;
    camera.set_scene_bounds(Vector3f::Zero(), 1.0f);
    camera.set_aspect(1.0f);
    const float pixel = camera.view_height() / float(size);
    const Eigen::Matrix3f axes = camera.orientation.toRotationMatrix();
    Buffer vertices(ctx, 2 * sizeof(WireVertex), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT,
                    VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
    for (const float slope : {0.0f, 0.13f})
    {
        for (const bool upright : {true, false})
        {
            float least = 1e9f, most = 0.0f;
            for (int step = 0; step <= 10; ++step)
            {
                const auto end = [&](float along) {
                    const float across = 5.0f + 0.1f * float(step) + slope * along;
                    const Vector3f p = camera.target + pixel * (upright ? axes * Vector3f(across, along, 0.0f)
                                                                        : axes * Vector3f(along, across, 0.0f));
                    return std::array<float, 3>{p.x(), p.y(), p.z()};
                };
                const auto a = end(-28.0f), b = end(28.0f); // (all of it: lavapipe loses parts of longer ones)
                const WireVertex line[] = {{a, a, b}, {b, b, a}};
                vertices.write(line, sizeof(line));
                MarkItem mark;
                mark.vertices = &vertices;
                mark.count = 2;
                mark.edges = mark.smooth = true;
                mark.color = {0.6f, 0.6f, 0.6f, 0.5f};
                mark.size = 1.5f;

                imgui.begin_offscreen_frame(float(size), float(size));
                ImDrawData* overlays = imgui.end_frame();
                const FrameUnderlay view{renderer.image(), {size, size}, {0, 0}};
                const RgbaImage image = frame.render(size, size, overlays,
                                                     [&](VkCommandBuffer cb) {
                                                         renderer.record(cb, camera.frustum(renderer.aspect()), {}, {},
                                                                         {}, settings, {&mark, 1});
                                                     },
                                                     settings.background, {&view, 1});
                float light = 0.0f;
                for (uint32_t y = 0; y < size; ++y)
                {
                    for (uint32_t x = 0; x < size; ++x)
                    {
                        light += std::pow(float(image.rgba[4 * (y * size + x)]) / 255.0f, 2.2f) -
                                 std::pow(std::round(settings.background[0] * 255.0f) / 255.0f, 2.2f);
                    }
                }
                least = std::min(least, light);
                most = std::max(most, light);
            }
            check(least > 0.0f && most - least < 0.04f * most,
                  std::format("{} line, slope {}: light {} .. {}", upright ? "upright" : "flat", slope, least, most));
        }
    }
}

} // namespace

void test_parallax_rendering(const VulkanContext& ctx)
{
    test_smooth_lines(ctx);
    std::cout << "parallax: picture and picking for eyes beside the window\n";
    constexpr uint32_t width = 320, height = 200;
    Scene scene(ctx);
    scene.add_mesh("sphere", proc::gen::uv_sphere(48, 24));
    OffscreenRenderer renderer(ctx);
    View view;
    view.settings.legend = LegendPlacement::Hidden;
    view.settings.show_edges = false;
    view.settings.background = {0.0f, 0.0f, 0.0f, 1.0f};
    renderer.render(scene, view, {}, width, height, /*fit=*/true);
    RayPicker picker;
    std::vector<uint8_t> previous;
    for (const Vector3f& eye : {Vector3f(0.0f, 0.0f, 2.0f), Vector3f(1.5f, 0.0f, 2.0f), Vector3f(-1.0f, 1.2f, 1.4f)})
    {
        view.camera.window = WindowView{.eye = eye, .depth = 0.2f, .scale = 0.9f};
        const RgbaImage image = renderer.render(scene, view, {}, width, height);
        const std::vector<DrawItem> items = scene.draw_items(view);
        int different = 0, hits = 0;
        for (uint32_t y = 2; y < height; y += 4)
        {
            for (uint32_t x = 2; x < width; x += 4)
            {
                PickRequest request;
                request.pixel = {float(x) + 0.5f, float(y) + 0.5f};
                request.viewport = {float(width), float(height)};
                request.camera = &view.camera;
                request.items = items;
                const bool hit = picker.pick(request).hit.has_value();
                int drawn = 0; // of the pixel and its neighbors
                for (uint32_t k = 0; k < 9; ++k)
                {
                    const uint8_t* p = &image.rgba[(size_t(y + k / 3 - 1) * width + (x + k % 3 - 1)) * 4];
                    drawn += p[0] + p[1] + p[2] > 6;
                }
                hits += hit;
                different += drawn == (hit ? 0 : 9); // (the outline covers pixels partly)
            }
        }
        check(hits > 200 && different == 0, std::format("eye ({}, {}, {}): {} hits, {} differ from the picture",
                                                        eye.x(), eye.y(), eye.z(), hits, different));
        check(image.rgba != previous, "another eye position, another picture");
        previous = image.rgba;
    }
}

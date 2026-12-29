#include "headset_benchmark.hpp"

#include "app/headset_mode.hpp"
#include "fake_headset.hpp"
#include "render/png.hpp"
#include "render/viewport_renderer.hpp"
#include "scene/scene.hpp"
#include "ui/imgui_layer.hpp"
#include "vulkan/context.hpp"
#include "vulkan/image_frame.hpp"

#include "core/generators/surface_generators.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <format>
#include <functional>
#include <iostream>
#include <memory>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace proc = mesh_tools::proc;
using namespace mesh_tools::viewer;
using namespace mesh_tools::viewer::headset;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

namespace
{

struct Options
{
    uint32_t width = 2200, height = 2420;
    int msaa = 1;
    int frames = 150;
    float outer_saving = HeadsetSettings{}.outer_saving;
    CalmLines calm_lines = HeadsetSettings{}.calm_lines;
    bool close = false;           // the scene fills the view
    bool inside = false;          // "Go inside" (SceneHands::go_inside())
    float opacity = 1.0f;         // of the surfaces
    int hz = 0;                   // pictures per second, like a headset (0: as many as possible)
    bool auto_resolution = false; // lower if that is too many (HeadsetSettings)
    float budget = HeadsetSettings{}.gpu_budget;
    bool menu = false; // it is open
    // The 3D view in the window for those who watch, this large (0: no window), and what it shows.
    uint32_t window_width = 0, window_height = 0;
    MonitorView monitor = HeadsetSettings{}.monitor;
    std::string only;           // looks whose name contains this
    std::filesystem::path save; // the last pictures: <name>_left_eye.png, ..., and the menu's
    std::vector<std::filesystem::path> files;
};

double cpu_ms() // of this thread
{
#ifdef CLOCK_THREAD_CPUTIME_ID
    timespec t{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
    return 1e3 * double(t.tv_sec) + 1e-6 * double(t.tv_nsec);
#else
    return 0.0;
#endif
}

// The 3D view in the window, like Application::render_views() (without the user interface).
class Window
{
  public:
    Window(const VulkanContext& ctx, uint32_t width, uint32_t height)
        : m_ctx(ctx), m_renderer(ctx, VK_SAMPLE_COUNT_4_BIT)
    {
        m_renderer.resize(width, height);
        VkCommandPoolCreateInfo pool{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
        pool.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
        pool.queueFamilyIndex = ctx.queue_family();
        vkCreateCommandPool(ctx.device(), &pool, nullptr, &m_pool);
        for (Frame& f : m_frames)
        {
            VkCommandBufferAllocateInfo allocate{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
            allocate.commandPool = m_pool;
            allocate.commandBufferCount = 1;
            vkAllocateCommandBuffers(ctx.device(), &allocate, &f.cb);
            VkFenceCreateInfo fence{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
            fence.flags = VK_FENCE_CREATE_SIGNALED_BIT;
            vkCreateFence(ctx.device(), &fence, nullptr, &f.done);
        }
    }
    ~Window()
    {
        m_ctx.wait_idle();
        for (const Frame& f : m_frames)
        {
            vkDestroyFence(m_ctx.device(), f.done, nullptr);
        }
        vkDestroyCommandPool(m_ctx.device(), m_pool, nullptr);
    }
    Window(const Window&) = delete;
    Window& operator=(const Window&) = delete;

    void draw(HeadsetMode& mode, Scene& scene, View& view)
    {
        ++drawn;
        mode.update_cameras(1.0f / 45.0f, {&view});
        if (mode.shows_pictures())
        {
            return;
        }
        View* views[] = {&view};
        scene.sync_views(views);
        ViewDrawLists lists = scene.draw_lists(view, {});
        mode.move_parts(lists);
        const RoomItems room = mode.add_room(view, lists.marks);
        Frame& f = m_frames[m_next];
        m_next = (m_next + 1) % m_frames.size();
        vkWaitForFences(m_ctx.device(), 1, &f.done, VK_TRUE, UINT64_MAX);
        vkResetFences(m_ctx.device(), 1, &f.done);
        VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
        vkBeginCommandBuffer(f.cb, &begin);
        m_renderer.record(f.cb, view.camera.frustum(m_renderer.aspect()), lists.items, lists.glyphs, lists.highlight,
                          view.settings, lists.marks, room);
        vkEndCommandBuffer(f.cb);
        VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
        submit.commandBufferCount = 1;
        submit.pCommandBuffers = &f.cb;
        vkQueueSubmit(m_ctx.queue(), 1, &submit, f.done);
    }
    double gpu_ms() const
    {
        return m_renderer.gpu_timer().total_ms();
    }
    size_t drawn = 0;

  private:
    struct Frame
    {
        VkCommandBuffer cb = VK_NULL_HANDLE;
        VkFence done = VK_NULL_HANDLE;
    };
    const VulkanContext& m_ctx;
    ViewportRenderer m_renderer;
    VkCommandPool m_pool = VK_NULL_HANDLE;
    std::array<Frame, 2> m_frames;
    size_t m_next = 0;
};

struct Look
{
    const char* name;
    std::function<void(RenderSettings&)> set;
    bool playing = false; // colored by a wave, a new time step every few pictures
};

// A wave through the mesh, as a complex field.
void add_wave(proc::Mesh64& mesh)
{
    std::vector<std::complex<double>> wave;
    for (size_t i = 0; i + 2 < mesh.points.size(); i += 3)
    {
        wave.push_back(std::polar(1.0, 6.0 * mesh.points[i]));
    }
    mesh.point_data["wave"] = mesh_tools::Field{"wave", 1, std::move(wave)};
}

void measure(const VulkanContext& ctx, const Options& options, const std::string& name,
             const std::function<SceneObject&(Scene&)>& fill)
{
    FakeHeadset& fake = fake_headset();
    fake.reset();
    fake.gpu = ctx.properties().deviceName;
    fake.width = options.width;
    fake.height = options.height;
    fake.rate = options.hz > 0 ? options.hz : 90.0;
    fake.hands[0].tracked = fake.hands[1].tracked = true;
    fake.hands[0].grip = fake.hands[0].aim = FakeHeadset::at(-0.2, 1.2, -0.2);
    fake.hands[1].grip = fake.hands[1].aim = FakeHeadset::at(0.2, 1.2, -0.2);

    Scene scene(ctx);
    SceneObject* object = &fill(scene);
    if (std::string_view("playing").find(options.only) != std::string_view::npos)
    {
        proc::Mesh64 mesh = *object->mesh;
        add_wave(mesh);
        const Eigen::Vector3d origin = object->origin;
        scene.remove(object->id);
        object = &scene.add_mesh(name, std::move(mesh), -origin);
    }
    View view;
    View* views[] = {&view};
    while (scene.busy()) // (the exploded view)
    {
        scene.update(view.settings);
        std::this_thread::sleep_for(5ms);
    }
    size_t triangles = 0, edges = 0;
    for (const DrawItem& item : scene.draw_items(view))
    {
        triangles += item.faces ? item.faces->triangle_count() : 0;
        edges += item.faces ? item.faces->edge_count() : 0;
    }

    Selection selection;
    HeadsetMode mode(ctx, scene, selection, 5ms);
    mode.settings.msaa_samples = options.msaa;
    mode.settings.outer_saving = options.outer_saving;
    mode.settings.calm_lines = options.calm_lines;
    mode.settings.monitor = options.monitor;
    std::unique_ptr<Window> window;
    if (options.window_width > 0)
    {
        window = std::make_unique<Window>(ctx, options.window_width, options.window_height);
    }
    mode.settings.auto_resolution = options.auto_resolution;
    mode.settings.gpu_budget = options.budget;
    mode.settings.hands.size = options.close ? 2.5f : mode.settings.hands.size;
    mode.set_enabled(true);
    for (int i = 0; i < 1000 && !mode.running(); ++i)
    {
        mode.update();
        std::this_thread::sleep_for(1ms);
    }
    auto next = Clock::now();
    std::vector<double> times; // of the frames
    Clock::duration slept{};   // in this one
    if (options.hz > 0)
    {
        fake.wait = [&] {
            const auto from = Clock::now();
            next = std::max(next + std::chrono::nanoseconds(1'000'000'000 / options.hz), from);
            std::this_thread::sleep_until(next);
            slept = Clock::now() - from;
        };
    }
    const auto draw = [&](int frames) {
        times.clear();
        for (int i = 0; i < frames; ++i)
        {
            const auto start = Clock::now();
            slept = {};
            mode.update();
            scene.update_time_series(1.0f / 90.0f);
            scene.sync_views(views);
            if (mode.frame(view, window ? window->gpu_ms() : 0.0).draw_window && window && !mode.window_rests())
            {
                window->draw(mode, scene, view);
            }
            fake.head.translation().x() = 0.002 * double(i % 50); // (nobody stands still)
            if (options.inside)                                   // (and looks around there)
            {
                fake.head.linear() = Eigen::AngleAxisd(0.13 * i, Eigen::Vector3d::UnitY()).toRotationMatrix();
            }
            else if (const auto bounds = scene.bounds_or_all(&view))
            {
                const Eigen::Vector3d there = mode.hands().placement().to_room(bounds->first.cast<double>());
                fake.head.linear() =
                    Eigen::Quaterniond::FromTwoVectors(-Eigen::Vector3d::UnitZ(), there - fake.head.translation())
                        .toRotationMatrix();
            }
            times.push_back(std::chrono::duration<double, std::milli>(Clock::now() - start - slept).count());
        }
    };
    const HeadsetInfo info = mode.status().info;
    if (info.eye_width != options.width || info.eye_height != options.height)
    {
        std::cout << std::format("PROBLEM: the pictures are {}x{}\n", info.eye_width, info.eye_height);
    }
    const Look looks[] = {{"surface + edges", [](RenderSettings&) {}},
                          {"surface", [](RenderSettings& s) { s.show_edges = false; }},
                          {"exploded",
                           [](RenderSettings& s) {
                               s.explode.enabled = true;
                               s.explode.value = s.explode.gap;
                           }},
                          {"playing", [](RenderSettings& s) { s.show_edges = false; }, true}};
    for (const Look& look : looks)
    {
        if (std::string_view(look.name).find(options.only) == std::string_view::npos)
        {
            continue;
        }
        view.settings = {};
        view.settings.surface_opacity = options.opacity;
        look.set(view.settings);
        scene.update(view.settings);
        if (look.playing)
        {
            object->set_color_by(FieldAssociation::Point, "wave", 0);
            scene.animate_harmonic(object->id, 60); // (30 steps per second)
        }
        if (options.inside)
        {
            draw(5);
            mode.go_inside();
        }
        if (options.menu && &look == &looks[0])
        {
            fake.hands[0].menu = true;
            draw(2);
            fake.hands[0].menu = false;
        }
        draw(40); // (clocks go up, the timer has results)
        const size_t windows_before = window ? window->drawn : 0;
        const double cpu_before = cpu_ms();
        const auto start = Clock::now();
        draw(options.frames);
        const double wall = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
        const double cpu = cpu_ms() - cpu_before;
        std::sort(times.begin(), times.end());
        const HeadsetStatus status = mode.status();
        std::string parts =
            window ? std::format("  window {:.2f} ms, {} times", window->gpu_ms(), window->drawn - windows_before)
                   : std::string();
        for (const auto& [part, ms] : mode.gpu_sections())
        {
            parts += std::format("  {} {:.2f}", part, ms);
        }
        std::cout << std::format("{:<16} {:>8} tri {:>8} edges  {:<16} frame {:6.2f} ms, 1 of 20 {:6.2f}, worst "
                                 "{:6.2f}  cpu {:5.2f}  gpu eyes {:6.2f}  {:3.0f} % |{}\n",
                                 name, triangles, edges, look.name, wall / options.frames,
                                 times[times.size() * 95 / 100], times.back(), cpu / options.frames, status.gpu_ms,
                                 100.0 * status.picture_width / options.width, parts)
                  << std::flush;
    }
    if (!options.save.empty())
    {
        mode.save_pictures(options.save);
        if (const RgbaImage menu = fake.picture(ctx, 0, /*over=*/true); !menu.rgba.empty())
        {
            std::filesystem::path path = options.save;
            path.replace_filename(options.save.stem().string() + "_menu.png");
            write_png(path, menu.width, menu.height, menu.rgba);
        }
    }
    if (!mode.status().problem.empty() || !fake.complaints.empty())
    {
        std::cout << "PROBLEM: " << mode.status().problem << "\n";
    }
}

} // namespace

int run_headset_benchmark(int argc, char** argv)
{
    Options options;
    for (int i = 0; i < argc; ++i)
    {
        const std::string_view arg = argv[i];
        if (arg == "--size" && i + 1 < argc)
        {
            std::sscanf(argv[++i], "%ux%u", &options.width, &options.height);
        }
        else if (arg == "--msaa" && i + 1 < argc)
        {
            options.msaa = std::atoi(argv[++i]);
        }
        else if (arg == "--save-outside" && i + 1 < argc) // 0..1
        {
            options.outer_saving = float(std::atof(argv[++i]));
        }
        else if (arg == "--budget" && i + 1 < argc) // 0.5..1, for --auto
        {
            options.budget = float(std::atof(argv[++i]));
        }
        else if (arg == "--frames" && i + 1 < argc)
        {
            options.frames = std::max(std::atoi(argv[++i]), 1);
        }
        else if (arg == "--hz" && i + 1 < argc)
        {
            options.hz = std::atoi(argv[++i]);
        }
        else if (arg == "--only" && i + 1 < argc)
        {
            options.only = argv[++i];
        }
        else if (arg == "--window" && i + 1 < argc)
        {
            std::sscanf(argv[++i], "%ux%u", &options.window_width, &options.window_height);
        }
        else if (arg == "--monitor" && i + 1 < argc) // right, left, both, scene, off
        {
            const std::string_view name = argv[++i];
            options.monitor = name == "left"    ? MonitorView::LeftEye
                              : name == "both"  ? MonitorView::BothEyes
                              : name == "scene" ? MonitorView::Scene
                              : name == "off"   ? MonitorView::Off
                                                : MonitorView::RightEye;
        }
        else if (arg == "--calm-lines" && i + 1 < argc) // off, filter, time
        {
            const std::string_view how = argv[++i];
            options.calm_lines = how == "off"      ? CalmLines::Off
                                 : how == "filter" ? CalmLines::Filter
                                                   : CalmLines::OverTime;
        }
        else if (arg == "--auto")
        {
            options.auto_resolution = true;
        }
        else if (arg == "--opacity" && i + 1 < argc)
        {
            options.opacity = float(std::atof(argv[++i]));
        }
        else if (arg == "--save" && i + 1 < argc)
        {
            options.save = argv[++i];
        }
        else if (arg == "--menu")
        {
            options.menu = true;
        }
        else if (arg == "--inside")
        {
            options.inside = true;
        }
        else if (arg == "--close")
        {
            options.close = true;
        }
        else
        {
            options.files.emplace_back(arg);
        }
    }
    const VulkanContext ctx({});
    ImageFrame window(ctx);
    const ImGuiLayer ui(ctx, window.render_pass());
    std::cout << std::format("{}, {}x{} per eye, {}x MSAA, {} frames\n", ctx.properties().deviceName, options.width,
                             options.height, options.msaa, options.frames);
    if (options.files.empty())
    {
        for (const int level : {4, 6, 7, 8})
        {
            measure(ctx, options, std::format("sphere {}", level), [&](Scene& scene) -> SceneObject& {
                return scene.add_mesh("sphere", proc::gen::icosphere(1.0, level));
            });
        }
    }
    for (const std::filesystem::path& file : options.files)
    {
        measure(ctx, options, file.stem().string(),
                [&](Scene& scene) -> SceneObject& { return scene.load_file(file); });
    }
    return EXIT_SUCCESS;
}

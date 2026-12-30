#include "cli.hpp"

#include "app/application.hpp"
#include "log/log.hpp"
#include "vulkan/loader.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <iterator>
#include <string_view>
#include <utility>

namespace mesh_tools::viewer
{

// Usage: mesh_viewer [options] [mesh files...]
//   --screenshot <file.png>  save the 3D view once everything is loaded, then quit
//   --explode                start in the exploded view
//   --nodes                  start with nodes shown
//   --no-edges               start without the lines of the mesh
//   --size <W>x<H>           window size (logical pixels), e.g. 2560x1600 for bigger screenshots
//   --labels <kinds>         id labels: nodes,edges,faces,cells (comma separated)
//   --labels-everywhere      camera-only zoomed-in id labels across the view
//   --labels-hover           also label what is under the mouse (see --mouse), not only the selection
//   --labels-element         hover shows the whole 3D element (all faces/edges/nodes) instead of only the surface face
//   --select-cell <id>       select cell <id> (block 0) of the first loaded mesh (repeatable)
//   --focus                  frame the selection once loaded (the F key), before --zoom
//   --compare                one 3D view per file (each shows its file), cameras linked
//   --screenshot-window      --screenshot saves the whole window, not only the 3D view
//   --screenshot-delay <s>   --screenshot waits this long once everything is there (playback, VR)
//   --offscreen              --screenshot / --benchmark without a window (nothing shows up on the
//                            desktop or takes the focus; --size in pixels), render-only (no BVH);
//                            also MESH_VIEWER_OFFSCREEN=1
//   --zoom <steps>           zoom in by mouse wheel steps after fitting the view
//   --view <direction>       look along +x, -x, +y, -y, +z, -z (from above), or iso (default)
//   --mouse <fx>,<fy>        assumed mouse position (fractions of the view), e.g. for screenshots
//   --filter <Type>          add a filter (e.g. Gradient, Glyphs) on the first mesh; repeat to
//                            chain filters, each on the first output of the previous one
//   --color <field>          color the first loaded mesh by point or cell field <field>
//   --step <k>               switch the first loaded time-series mesh to 0-based step <k>
//   --lock-range             keep the color bar min/max fixed when switching time steps
//   --harmonic <n>           play the complex fields of the first mesh as n time steps per period
//   --parallax               start with the parallax view on: the camera follows your eyes, and the
//                            3D view becomes a window into the scene
//   --camera <source>        --parallax with this camera (/dev/video1, its name on Windows) or a recording
//                            (a directory of JPEG / PNG images, or a .mjpeg file)
//   --eye <x>,<y>,<z>        the parallax view for a fixed eye position instead of a camera: mm from the
//                            middle of the display, right, up, towards the viewer
//   --stereo [glasses]       start with stereo on, for glasses with colored lenses: red-cyan or green-magenta
//                            (without: those chosen last, red-cyan at first)
//   --vr                     start with VR on: the scene stands in the room of whoever wears the headset
//   --vr-monitor <view>      --vr; the monitor shows: right (eye), left, both, scene (the person in it) or off
//   --fullscreen             start in fullscreen (F11)
//   --benchmark <frames>     once loaded, orbit the camera for that many frames, log CPU / GPU
//                            timings per phase and pass, then quit
int run_cli(int argc, const char* const* argv, std::string* fatal_error)
{
    try
    {
        ApplicationConfig config;
        config.window.title = "mesh_viewer";
        for (int i = 1; i < argc; ++i)
        {
            const std::string_view arg = argv[i];
            if (arg == "--screenshot" && i + 1 < argc)
            {
                config.screenshot = argv[++i];
            }
            else if (arg == "--explode")
            {
                config.explode = true;
            }
            else if (arg == "--nodes")
            {
                config.show_nodes = true;
            }
            else if (arg == "--no-edges")
            {
                config.show_edges = false;
            }
            else if (arg == "--size" && i + 1 < argc)
            {
                int w = 0, h = 0;
                if (std::sscanf(argv[++i], "%dx%d", &w, &h) == 2 && w > 0 && h > 0)
                {
                    config.window.width = w;
                    config.window.height = h;
                }
            }
            else if (arg == "--labels" && i + 1 < argc)
            {
                config.labels = argv[++i];
            }
            else if (arg == "--zoom" && i + 1 < argc)
            {
                config.zoom = std::strtof(argv[++i], nullptr);
            }
            else if (arg == "--labels-everywhere")
            {
                config.labels_everywhere = true;
            }
            else if (arg == "--labels-hover")
            {
                config.labels_hover = true;
            }
            else if (arg == "--labels-element")
            {
                config.labels_element = true;
            }
            else if (arg == "--focus")
            {
                config.focus = true;
            }
            else if (arg == "--select-cell" && i + 1 < argc)
            {
                config.select_cells.push_back(static_cast<uint64_t>(std::strtoull(argv[++i], nullptr, 10)));
            }
            else if (arg == "--mouse" && i + 1 < argc)
            {
                float x = 0.5f, y = 0.5f;
                if (std::sscanf(argv[++i], "%f,%f", &x, &y) == 2)
                {
                    config.mouse = Eigen::Vector2f(x, y);
                }
            }
            else if (arg == "--benchmark" && i + 1 < argc)
            {
                config.benchmark_frames = std::atoi(argv[++i]);
            }
            else if (arg == "--filter" && i + 1 < argc)
            {
                config.filters.emplace_back(argv[++i]);
            }
            else if (arg == "--color" && i + 1 < argc)
            {
                config.color_field = argv[++i];
            }
            else if (arg == "--step" && i + 1 < argc)
            {
                const int s = std::atoi(argv[++i]);
                if (s >= 0)
                {
                    config.time_step = static_cast<size_t>(s);
                }
            }
            else if (arg == "--compare")
            {
                config.compare = true;
            }
            else if (arg == "--screenshot-delay" && i + 1 < argc)
            {
                config.screenshot_delay = std::atof(argv[++i]);
            }
            else if (arg == "--screenshot-window")
            {
                config.screenshot_window = true;
            }
            else if (arg == "--offscreen")
            {
                config.offscreen = true;
            }
            else if (arg == "--lock-range")
            {
                config.lock_color_range = true;
            }
            else if (arg == "--back-faces")
            {
                config.tint_back_faces = true;
            }
            else if (arg == "--harmonic" && i + 1 < argc)
            {
                config.harmonic_steps = std::atoi(argv[++i]);
            }
            else if (arg == "--vr")
            {
                config.headset = true;
            }
            else if (arg == "--vr-monitor" && i + 1 < argc)
            {
                using headset::MonitorView;
                const std::string_view view = argv[++i];
                const std::pair<std::string_view, MonitorView> views[] = {{"right", MonitorView::RightEye},
                                                                          {"left", MonitorView::LeftEye},
                                                                          {"both", MonitorView::BothEyes},
                                                                          {"scene", MonitorView::Scene},
                                                                          {"off", MonitorView::Off}};
                const auto it = std::find_if(std::begin(views), std::end(views),
                                             [&](const auto& v) { return v.first == view; });
                if (it == std::end(views))
                {
                    std::fprintf(stderr, "--vr-monitor needs right, left, both, scene or off\n");
                    return 1;
                }
                config.headset = true;
                config.monitor_view = it->second;
            }
            else if (arg == "--stereo")
            {
                config.stereo = true;
                const std::string_view next = i + 1 < argc ? argv[i + 1] : "";
                if (next == "red-cyan" || next == "green-magenta")
                {
                    config.glasses = next == "red-cyan" ? stereo::Glasses::RedCyan : stereo::Glasses::GreenMagenta;
                    ++i;
                }
            }
            else if (arg == "--parallax")
            {
                config.parallax = true;
            }
            else if (arg == "--camera" && i + 1 < argc)
            {
                config.camera = argv[++i];
                config.parallax = true;
            }
            else if (arg == "--eye" && i + 1 < argc)
            {
                Eigen::Vector3f eye;
                if (std::sscanf(argv[++i], "%f,%f,%f", &eye.x(), &eye.y(), &eye.z()) != 3 || !(eye.z() > 0.0f))
                {
                    std::fprintf(stderr, "--eye needs <x>,<y>,<z> in mm, z > 0\n");
                    return 1;
                }
                config.fixed_eye = eye;
            }
            else if (arg == "--view" && i + 1 < argc)
            {
                const std::string_view name = argv[++i];
                config.view_preset = parse_view_preset(name);
                if (!config.view_preset)
                {
                    std::fprintf(stderr, "--view: +x, -x, +y, -y, +z, -z or iso\n");
                    return 1;
                }
            }
            else if (arg == "--fullscreen")
            {
                config.fullscreen = true;
            }
            else if (arg == "--device" && i + 1 < argc)
            {
                set_preferred_vulkan_device(argv[++i]);
            }
            else if (arg == "--list-devices")
            {
                const auto devices = list_vulkan_devices();
                if (devices.empty())
                {
                    std::printf("No Vulkan devices. %s\n", vulkan_install_hint().c_str());
                    return 1;
                }
                for (const auto& d : devices)
                {
                    std::printf("%u: %s (%s, Vulkan %u.%u%s)\n", d.index, d.name.c_str(), d.type.c_str(),
                                VK_API_VERSION_MAJOR(d.api_version), VK_API_VERSION_MINOR(d.api_version),
                                d.graphics ? "" : ", cannot draw");
                }
                return 0;
            }
            else if (arg == "--help" || arg == "-h")
            {
                std::puts(
                    "Usage: mesh_viewer [options] [mesh files...]\n"
                    "  --screenshot <file.png>  save the 3D view once everything is loaded, then quit\n"
                    "  --explode                start in the exploded view\n"
                    "  --nodes                  start with nodes shown\n"
                    "  --no-edges               start without the lines of the mesh\n"
                    "  --size <W>x<H>           window size (logical pixels), e.g. 1600x1000\n"
                    "  --labels <kinds>         id labels: nodes,edges,faces,cells (comma separated)\n"
                    "  --labels-everywhere      camera-only zoomed-in id labels across the view\n"
                    "  --labels-hover           also label what is under the mouse (see --mouse)\n"
                    "  --labels-element         hover shows the whole element instead of only the surface face\n"
                    "  --select-cell <id>       select cell <id> (block 0) of the first loaded mesh (repeatable)\n"
                    "  --focus                  frame the selection once loaded (the F key), before --zoom\n"
                    "  --zoom <steps>           zoom in by mouse wheel steps after fitting the view\n"
                    "  --view <direction>       look along +x, -x, +y, -y, +z, -z (from above), or iso (default)\n"
                    "  --mouse <fx>,<fy>        assumed mouse position (fractions of the view)\n"
                    "  --filter <Type>          add a filter (e.g. Gradient, Glyphs) on the first mesh\n"
                    "  --color <field>          color the first loaded mesh by point or cell field\n"
                    "  --step <k>               switch the first time-series mesh to 0-based step <k>\n"
                    "  --lock-range             keep the color bar min/max fixed across time steps\n"
                    "  --compare                one 3D view per file (each shows its file), cameras linked\n"
                    "  --screenshot-window      --screenshot saves the whole window, not only the 3D view\n"
                    "  --screenshot-delay <s>   --screenshot waits this long once everything is there\n"
                    "  --offscreen              --screenshot / --benchmark without a window: nothing shows up\n"
                    "                           or takes the focus (--size in pixels); also MESH_VIEWER_OFFSCREEN=1\n"
                    "  --harmonic <n>           play the complex fields of the first mesh as n steps per period\n"
                    "  --back-faces             tint surface faces seen from behind (orientation check)\n"
                    "                           (with --step k: show step k, paused)\n"
                    "  --parallax               start with the parallax view on: the camera follows your eyes, and\n"
                    "                           the 3D view becomes a window into the scene\n"
                    "  --camera <source>        --parallax with this camera, or a recording (a directory of images or\n"
                    "                           a .mjpeg file)\n"
                    "  --eye <x>,<y>,<z>        the parallax view for a fixed eye position (mm from the middle of the\n"
                    "                           display: right, up, towards the viewer) instead of a camera\n"
                    "  --stereo [glasses]       start with stereo on, for glasses with colored lenses: red-cyan or\n"
                    "                           green-magenta (without: those chosen last, red-cyan at first)\n"
                    "  --vr                     start with VR on (needs an OpenXR headset, e.g. a Quest with WiVRn\n"
                    "                           on Linux or Meta Horizon Link on Windows)\n"
                    "  --vr-monitor <view>      --vr; what the monitor shows: right, left (eye), both, scene (the\n"
                    "                           person in it) or off\n"
                    "  --fullscreen             start in fullscreen (F11)\n"
                    "  --benchmark <frames>     orbit the camera for N frames, log timings, then quit\n"
                    "  --device <n|name>        Vulkan device: index or part of the name (default: a discrete GPU,\n"
                    "                           then integrated, then the CPU); also MESH_VIEWER_DEVICE\n"
                    "  --list-devices           list the Vulkan devices and quit");
                return 0;
            }
            else if (arg.starts_with("--"))
            {
                std::fprintf(stderr, "Unknown or incomplete option: %.*s (try --help)\n", int(arg.size()), arg.data());
                return 1;
            }
            else
            {
                config.files_to_open.emplace_back(arg);
            }
        }

        if (const char* env = std::getenv("MESH_VIEWER_OFFSCREEN"); env && std::string_view(env) == "1")
        {
            config.offscreen = true;
        }
        if (config.offscreen)
        {
            if (config.screenshot.empty() && config.benchmark_frames == 0)
            {
                if (std::getenv("MESH_VIEWER_OFFSCREEN") == nullptr)
                {
                    std::fprintf(stderr, "--offscreen needs --screenshot or --benchmark (nothing to show otherwise)\n");
                    return 1;
                }
                config.offscreen = false; // the variable only affects batch runs: a normal window
            }
            config.window.headless = config.offscreen;
        }

        Application app(config);
        return app.run();
    }
    catch (const std::exception& e)
    {
        logging::error("Fatal error: {}", e.what());
        logging::Logger::instance().flush();
        if (fatal_error)
        {
            *fatal_error = e.what();
        }
        return 1;
    }
}

} // namespace mesh_tools::viewer

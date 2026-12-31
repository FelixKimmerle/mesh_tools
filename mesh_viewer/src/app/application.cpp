#include "application.hpp"

#include <cfloat>

#include "core/generators/surface_generators.hpp"
#include "platform/paths.hpp"
#include "render/png.hpp"
#include "ui/dock_layout.hpp"
#include "ui/panel_names.hpp"
#include "ui/properties_panel.hpp"
#include "ui/scene_panel.hpp"
#include "ui/settings_panel.hpp"
#include "ui/viewport_panel.hpp"
#include "viewer_log.hpp"

#include <imgui.h>
#include <imgui_internal.h> // AddSettingsHandler (the application settings in the layout file)

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

namespace mesh_tools::viewer
{

namespace
{
// Clear color of the swapchain (only visible behind the UI).
constexpr std::array<float, 4> window_clear_color = {0.45f, 0.55f, 0.60f, 1.00f};
} // namespace

// =============================================================================
// LoggingSetup
// =============================================================================

LoggingSetup::LoggingSetup(bool log_file)
{
    auto& logger = logging::Logger::instance();
    ui = std::make_shared<logging::RingBufferSink>(5000);
    logger.add_sink(ui);
    if (!log_file)
    {
        return;
    }

    file = std::make_shared<logging::FileSink>(
        logging::FileSink::timestamped_path(log_dir(), "mesh_viewer"));
    if (file->is_open())
    {
        logger.add_sink(file);
        viewer_log.info("Log file: {}", file->path().string());
    }
    else
    {
        viewer_log.warning("Could not open log file {}", file->path().string());
    }
}

LoggingSetup::~LoggingSetup()
{
    auto& logger = logging::Logger::instance();
    logger.flush();
    if (file)
    {
        logger.remove_sink(file);
    }
    logger.remove_sink(ui);
}

// =============================================================================
// Application
// =============================================================================

Application::Application(const ApplicationConfig& config) : Application(config, nullptr)
{
}

Application::Application(const ApplicationConfig& config, const ExternalSession& session)
    : Application(config, &session)
{
}

Application::Application(const ApplicationConfig& config, const ExternalSession* session)
    : m_logging(config.log_file), m_window(config.window),
      m_own_vulkan(session ? nullptr : std::make_unique<VulkanContext>(m_window.required_vulkan_extensions())),
      m_vulkan(session ? session->ctx : *m_own_vulkan),
      m_selection(session ? session->selection : m_own_selection),
      m_reduced_ui(config.reduced_ui)
{
    if (session)
    {
        // the window's surface needs instance extensions the caller's context was created with
        const auto available = VulkanContext::available_surface_extensions();
        for (const char* needed : m_window.required_vulkan_extensions())
        {
            if (std::none_of(available.begin(), available.end(),
                             [&](const char* e) { return std::string_view(e) == needed; }))
            {
                throw std::runtime_error(std::string("the Vulkan context cannot present to this window: no ") +
                                         needed);
            }
        }
    }
    if (m_window.headless())
    {
        if (session)
        {
            throw std::runtime_error("an offscreen application cannot show an external session");
        }
        m_image_frame = std::make_unique<ImageFrame>(m_vulkan);
        m_imgui = std::make_unique<ImGuiLayer>(m_vulkan, m_image_frame->render_pass());
    }
    else
    {
        int width = 0, height = 0;
        m_window.framebuffer_size(width, height);
        m_swapchain =
            std::make_unique<Swapchain>(m_vulkan, m_window.create_surface(m_vulkan.instance()), width, height);
        m_swapchain->set_clear_color(window_clear_color);
        m_window.show();
        m_imgui = std::make_unique<ImGuiLayer>(m_window, m_vulkan, *m_swapchain);
    }
    m_persist_layout = !session && !config.reduced_ui && config.screenshot.empty() && config.benchmark_frames == 0;
    if (m_persist_layout)
    {
        load_layout(); // before the views: their anti-aliasing
    }
    JobProgress::set_show_after_seconds(m_app.progress_delay_ms / 1000.0);
    m_applied_msaa = m_app.msaa_samples;
    m_scene = session ? session->scene : std::make_shared<Scene>(m_vulkan);
    // A window to interact with needs picking and the exploded view ready (a Python scene may
    // come from offscreen plotting, which built neither); offscreen only renders.
    m_scene->set_interactive(!m_window.headless());
    if (session)
    {
        for (const auto& view : session->views)
        {
            add_view(view);
        }
    }
    if (m_views.empty())
    {
        add_view(std::make_shared<View>());
    }
    m_gpu_picker = std::make_unique<GpuPicker>(m_vulkan);

    set_up_immersive(config);
    m_window.set_event_handler([this](const SDL_Event& e) { handle_event(e); });

    m_batch_screenshot = config.screenshot;
    if (config.benchmark_frames > 0)
    {
        m_benchmark = std::make_unique<Benchmark>(config.benchmark_frames);
    }
    m_filter_chain = config.filters;
    m_pending_color = config.color_field;
    m_pending_step = config.time_step;
    m_lock_color_range = config.lock_color_range;
    m_pending_harmonic = config.harmonic_steps;
    settings().labels.nodes = config.labels.find("nodes") != std::string::npos;
    settings().labels.edges = config.labels.find("edges") != std::string::npos;
    settings().labels.faces = config.labels.find("faces") != std::string::npos;
    settings().labels.elements =
        config.labels.find("cells") != std::string::npos || config.labels.find("elements") != std::string::npos;
    if (config.labels_everywhere)
    {
        settings().labels.scope = IdLabelSettings::Scope::Everywhere;
    }
    if (config.labels_hover)
    {
        settings().labels.scope = IdLabelSettings::Scope::SelectionAndHover;
    }
    if (config.labels_element)
    {
        settings().labels.hover_target = IdLabelSettings::Target::WholeElement;
    }
    m_pending_select_cells = config.select_cells;
    m_batch_mouse = config.mouse;
    m_pending_zoom = config.zoom;
    m_pending_focus = config.focus;
    settings().show_nodes = config.show_nodes;
    if (!config.show_edges)
    {
        settings().show_edges = false;
    }
    if (config.tint_back_faces) // (on by default; a figure's show() keeps the figure's setting)
    {
        settings().tint_back_faces = true;
    }
    if (config.explode)
    {
        settings().explode.toggle();
    }

    if (config.view_preset)
    {
        camera().set_view(*config.view_preset, /*animate=*/false); // (kept when the files are framed)
    }

    m_screenshot_window = config.screenshot_window;
    m_screenshot_delay = config.screenshot_delay;
    if (config.compare && config.files_to_open.size() > 1)
    {
        m_compare_files = config.files_to_open;
        for (size_t i = 1; i < m_compare_files.size(); ++i)
        {
            add_view(std::make_shared<View>(*m_views.front().view));
        }
        for (ViewSlot& slot : m_views)
        {
            slot.view->camera_linked = true;
        }
    }
    for (const auto& path : config.files_to_open)
    {
        import_file(path);
    }
    if (config.files_to_open.empty() && config.startup_sphere)
    {
        add_uv_sphere();
    }
}

void Application::set_up_immersive(const ApplicationConfig& config)
{
    m_parallax = std::make_unique<ParallaxMode>(m_vulkan, m_window, *m_imgui);
    // Batch runs use the user's settings only if they are about the parallax view, and never save them.
    const bool batch = !config.screenshot.empty() || config.benchmark_frames > 0;
    if (!batch || config.parallax || config.fixed_eye)
    {
        m_parallax->load_settings(parallax_file(), /*save=*/!batch);
    }
    if (!config.camera.empty())
    {
        m_parallax->controller().settings.camera.source = config.camera;
    }
    m_parallax->controller().fixed_eye = config.fixed_eye;
    m_parallax->set_enabled(config.parallax || config.fixed_eye);
    m_window.set_fullscreen(config.fullscreen);
    m_stereo = std::make_unique<StereoMode>(m_vulkan, m_window);
    if (!batch || config.stereo)
    {
        m_stereo->load_settings(stereo_file(), /*save=*/!batch);
    }
    m_stereo->settings.glasses = config.glasses.value_or(m_stereo->settings.glasses);
    m_stereo->set_enabled(config.stereo);
    m_headset = std::make_unique<HeadsetMode>(m_vulkan, *m_scene, m_selection);
    if (!batch)
    {
        m_headset->load_settings(headset_file(), /*save=*/true);
    }
    m_headset->settings.monitor = config.monitor_view.value_or(m_headset->settings.monitor);
    if (config.headset)
    {
        toggle_headset();
    }
}

Application::~Application()
{
    m_vulkan.wait_idle();
    for (const ViewSlot& slot : m_views) // (they may be shared with a Python figure)
    {
        slot.view->camera.window.reset();
        slot.view->camera.head.reset();
        slot.view->camera.also_visible.reset();
    }
}

namespace
{
// The application settings in the layout file, as an ImGui settings section:
//   [MeshViewer][App]
//   save_layout=1
//   ...
// Read by LoadIniSettingsFromMemory, written by SaveIniSettingsToMemory with the windows and docking.
void register_app_settings(AppSettings& app)
{
    ImGuiSettingsHandler handler;
    handler.TypeName = "MeshViewer";
    handler.TypeHash = ImHashStr("MeshViewer");
    handler.UserData = &app;
    handler.ReadOpenFn = [](ImGuiContext*, ImGuiSettingsHandler* h, const char* name) -> void* {
        return std::string_view(name) == "App" ? h->UserData : nullptr;
    };
    handler.ReadLineFn = [](ImGuiContext*, ImGuiSettingsHandler*, void* entry, const char* line) {
        auto& a = *static_cast<AppSettings*>(entry);
        int i = 0;
        float f = 0.0f;
        if (std::sscanf(line, "save_layout=%d", &i) == 1)
            a.save_layout = i != 0;
        else if (std::sscanf(line, "render_on_demand=%d", &i) == 1)
            a.render_on_demand = i != 0;
        else if (std::sscanf(line, "vsync=%d", &i) == 1)
            a.vsync = i != 0;
        else if (std::sscanf(line, "msaa_samples=%d", &i) == 1)
            a.msaa_samples = std::clamp(i, 1, 8);
        else if (std::sscanf(line, "progress_delay_ms=%f", &f) == 1)
            a.progress_delay_ms = std::clamp(f, 0.0f, 10000.0f);
    };
    handler.WriteAllFn = [](ImGuiContext*, ImGuiSettingsHandler* h, ImGuiTextBuffer* out) {
        const auto& a = *static_cast<const AppSettings*>(h->UserData);
        out->appendf(
            "[MeshViewer][App]\nsave_layout=%d\nrender_on_demand=%d\nvsync=%d\nmsaa_samples=%d\nprogress_delay_ms=%g\n\n",
            a.save_layout ? 1 : 0, a.render_on_demand ? 1 : 0, a.vsync ? 1 : 0, a.msaa_samples, a.progress_delay_ms);
    };
    ImGui::AddSettingsHandler(&handler);
}
} // namespace

void Application::load_layout()
{
    // Only "save_layout=1" restores anything: with it off, the file holds just that flag and the
    // viewer starts with its defaults (no question on exit: the checkbox decides).
    register_app_settings(m_app);
    const std::filesystem::path path = layout_file();
    std::ifstream in(path, std::ios::binary);
    if (!in)
    {
        return;
    }
    const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    if (text.find("\nsave_layout=1") == std::string::npos)
    {
        return;
    }
    ImGui::LoadIniSettingsFromMemory(text.data(), text.size());
    // the dock space comes from the file, if it has one (else the default layout is built)
    m_dock.built = text.find("\nDockSpace ") != std::string::npos;
    viewer_log.info("Restored the layout from {}", path.string());
}

void Application::save_layout() const
{
    if (!m_persist_layout)
    {
        return;
    }
    const std::filesystem::path path = layout_file();
    std::ofstream out(path, std::ios::binary);
    if (!out)
    {
        viewer_log.warning("Could not write the layout file {}", path.string());
        return;
    }
    if (m_app.save_layout)
    {
        size_t size = 0;
        const char* text = ImGui::SaveIniSettingsToMemory(&size);
        out.write(text, static_cast<std::streamsize>(size));
        viewer_log.info("Saved the layout to {}", path.string());
    }
    else
    {
        out << "[MeshViewer][App]\nsave_layout=0\n";
    }
}

void Application::apply_app_settings()
{
    if (std::exchange(m_app.reset_layout, false))
    {
        m_dock.built = false; // draw_dockspace() builds the default layout again
    }
    JobProgress::set_show_after_seconds(m_app.progress_delay_ms / 1000.0);
    if (m_applied_msaa != m_app.msaa_samples)
    {
        // new render targets and pipelines; nothing may use the old ones any more
        m_vulkan.wait_idle();
        for (ViewSlot& slot : m_views)
        {
            slot.renderer = make_renderer();
            slot.stereo.reset(); // (frame() makes a new one)
        }
        m_applied_msaa = m_app.msaa_samples;
        viewer_log.info("Anti-aliasing: {}", m_app.msaa_samples > 1 ? std::format("{}x MSAA", static_cast<int>(m_views.front().renderer->samples())) : std::string("off"));
    }
}

bool Application::idle() const
{
    // a grace period after the last activity: ImGui's hover effects and tooltip delays settle
    constexpr auto grace = std::chrono::milliseconds(1000);
    return !m_headset->running() && m_app.render_on_demand && std::chrono::steady_clock::now() - m_last_active > grace;
}

int Application::run()
{
    const auto start = std::chrono::steady_clock::now();
    size_t frames = 0;
    while (!m_window.should_close())
    {
        // Idle: nothing on screen would change, so wait for input instead of drawing. The
        // timeout only rechecks; whatever runs in the background keeps the app active anyway.
        // (with VR on, a headset can turn up)
        if (idle() && !m_window.wait_event(m_headset->enabled() ? 100 : 250) && !m_headset->update())
        {
            continue;
        }
        if (m_window.headless() && m_scene->busy())
        {
            // Nobody watches the frames: while background jobs run, don't spin the GPU (and
            // the CPU cores the jobs and the user's other programs need).
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        frame();
        ++frames;
    }
    save_layout();
    m_parallax->save_settings();
    m_stereo->save_settings();
    m_headset->save_settings();
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    viewer_log.info("Drew {} frames in {:.1f} s{}", frames, seconds, m_app.render_on_demand ? " (render on demand)" : "");
    viewer_log.info("Shutting down");
    return 0;
}

void Application::handle_event(const SDL_Event& event)
{
    m_stereo->handle_event(event);
    if (m_parallax->handle_event(event)) // on another display
    {
        if (event.type == SDL_EVENT_KEY_DOWN && event.key.key == SDLK_S && !event.key.repeat)
        {
            event.key.mod & SDL_KMOD_SHIFT ? m_stereo->swap_eyes() : m_stereo->set_enabled(!m_stereo->enabled());
        }
        return;
    }
    if (event.type == SDL_EVENT_DROP_FILE && event.drop.data && event.drop.data[0] != '\0')
    {
        import_file(std::filesystem::path(event.drop.data));
        return;
    }
    if (event.type == SDL_EVENT_KEY_DOWN && event.key.key == SDLK_F12)
    {
        m_screenshot_requested = true;
    }
    if (event.type == SDL_EVENT_KEY_DOWN && event.key.key == SDLK_F11 && !event.key.repeat)
    {
        m_window.set_fullscreen(!m_window.fullscreen());
    }
    // ESC clears the selection first and quits on a second press, unless the user
    // is typing or ESC is meant for the file dialog or quick launcher.
    if (event.type == SDL_EVENT_KEY_DOWN && event.key.key == SDLK_ESCAPE && !ImGui::GetIO().WantTextInput &&
        !m_file_dialog.is_open() && !m_launcher.is_open())
    {
        if (!m_selection.empty())
        {
            m_selection.clear();
        }
        else
        {
            m_window.request_close();
        }
    }
}

void Application::frame()
{
    using clock = std::chrono::steady_clock;
    std::array<double, Benchmark::num_phases> phase_ms{};
    clock::time_point phase_start = clock::now();
    const clock::time_point frame_start = phase_start;
    auto end_phase = [&](Benchmark::Phase phase) {
        const clock::time_point now = clock::now();
        phase_ms[phase] += std::chrono::duration<double, std::milli>(now - phase_start).count();
        phase_start = now;
    };

    m_events_this_frame = m_window.poll_events();
    apply_app_settings(); // changed in the last frame's Settings panel

    // A headset sets the pace and goes first; the window is drawn with some of its pictures.
    if (m_headset->update())
    {
        m_last_active = clock::now();
    }
    if (m_headset->running() && !headset_frame())
    {
        return;
    }

    // (somebody with a headset still sees the scene then: it goes on, only the window does not)
    // With MonitorView::Off, twice a second is enough for the window, unless somebody uses it.
    const bool rests = m_headset->running() && m_headset->window_rests() && !m_benchmark;
    const bool due = clock::now() - m_window_drawn_at > std::chrono::milliseconds(500);
    const bool minimized = m_window.is_minimized() || (rests && m_events_this_frame == 0 && !due);
    if (minimized && !m_headset->running())
    {
        SDL_Delay(10);
        return;
    }

    int width = 0, height = 0;
    m_window.framebuffer_size(width, height);
    if (m_swapchain && !minimized)
    {
        m_swapchain->update(width, height);
    }
    end_phase(Benchmark::Events);

    // Pick up finished background jobs (imports, exploded geometry).
    const std::vector<ObjectId> added = m_scene->update(merged_settings());
    update_scene_bounds();
    if (!added.empty() && m_fit_pending)
    {
        for (ViewSlot& slot : m_views)
        {
            slot.view->camera.fit();
        }
    }
    m_fit_pending = m_fit_pending && m_scene->pending_imports() > 0; // (also if one could not be read)
    std::erase_if(m_selection.items, [this](const SelectionItem& i) { return !m_scene->contains(i.object); });
    apply_pending_cli_actions(added);

    // Animations (delta time of the previous frame).
    // (clamped: after an idle wait the last frame's delta is the whole wait, and an animation
    // started now would jump to its end)
    const clock::time_point now = clock::now();
    const float passed = std::chrono::duration<float>(now - std::exchange(m_animated_at, now)).count();
    const float dt = std::min(minimized || rests ? passed : ImGui::GetIO().DeltaTime, 0.1f);
    if (m_pending_focus && !m_fit_pending && !camera().animating() && !m_scene->objects().empty())
    {
        focus_selection();
        m_pending_focus = false;
    }
    if (m_pending_zoom != 0.0f && !m_pending_focus && !m_fit_pending && !camera().animating() &&
        !m_scene->objects().empty())
    {
        camera().zoom(m_pending_zoom);
        m_pending_zoom = 0.0f;
    }
    if (m_benchmark && m_benchmark_running)
    {
        camera().orbit(4.0f, 0.0f); // a different view every frame: nothing can be reused
    }
    const bool ts_playing = m_scene->update_time_series(dt);
    bool animating = ts_playing;
    for (ViewSlot& slot : m_views)
    {
        if (slot.renderer->ready())
        {
            slot.view->camera.set_aspect(slot.renderer->aspect()); // framing fits the panel's shape
        }
        animating = slot.view->camera.update(dt) || animating;
        animating = slot.view->settings.explode.update(dt) || animating;
    }
    m_depth_note = std::max(m_depth_note - dt, 0.0f);
    const bool looking_around = m_parallax->update(dt, parallax_views(), m_active);
    m_stereo->update(dt);
    for (ViewSlot& slot : m_views)
    {
        slot.view->camera.set_field_of_view(m_stereo->field_of_view().value_or(Camera::usual_fov_y));
        m_stereo->prepare(slot.stereo, static_cast<VkSampleCountFlagBits>(m_applied_msaa));
    }
    m_headset->update_cameras(dt, view_pointers(headset_view()));
    end_phase(Benchmark::SceneJobs);
    if (minimized)
    {
        return;
    }
    m_window_drawn_at = clock::now();

    if (m_image_frame)
    {
        m_imgui->begin_offscreen_frame(float(width), float(height)); // fixed 1/60 s steps
    }
    else
    {
        m_imgui->begin_frame();
    }
    draw_ui();
    ImDrawData* draw_data = m_imgui->end_frame();
    end_phase(Benchmark::Ui);
    phase_ms[Benchmark::Labels] = std::exchange(m_labels_ms_this_frame, 0.0);
    phase_ms[Benchmark::Ui] -= phase_ms[Benchmark::Labels];

    if (draw_data)
    {
        const bool vsync = m_app.vsync && !m_headset->running(); // (the headset must not wait for the monitor)
        if (m_swapchain && m_swapchain->vsync() != vsync)
        {
            m_swapchain->set_vsync(vsync);
        }
        if (m_swapchain)
        {
            m_swapchain->set_waiting(!m_headset->running());
        }
        double record_ms = 0.0, draw_lists_ms = 0.0, submit_ms = 0.0;
        render_views(draw_data, record_ms, draw_lists_ms, submit_ms);
        phase_ms[Benchmark::DrawLists] += draw_lists_ms;
        phase_ms[Benchmark::Record] = record_ms;
        phase_ms[Benchmark::Submit] += submit_ms;
        phase_start = clock::now();
    }
    m_imgui->render_platform_windows();
    if (draw_data && m_swapchain)
    {
        m_swapchain->present();
        m_parallax->present_outputs();
    }
    end_phase(Benchmark::Present);
    handle_screenshots(animating);
    update_benchmark(animating, phase_ms,
                     std::chrono::duration<double, std::milli>(clock::now() - frame_start).count());

    // Whatever can change the picture next frame keeps drawing (render on demand).
    const bool active =
        m_events_this_frame > 0 || animating || looking_around || m_scene->busy() || m_fit_pending ||
        ImGui::GetIO().WantTextInput || m_benchmark || !m_batch_screenshot.empty() || m_screenshot_requested ||
        !m_filter_chain.empty() || m_pending_step.has_value() || !m_pending_color.empty() || m_pending_focus ||
        m_pending_zoom != 0.0f || m_depth_note > 0.0f ||
        m_stereo->moving() || std::any_of(m_views.begin(), m_views.end(), [](const ViewSlot& v) {
            return v.renderer->sorting() || (v.stereo && v.stereo->picture.sorting());
        });
    if (active)
    {
        m_last_active = clock::now();
    }
}

bool Application::headset_frame()
{
    m_scene->sync_views(view_pointers());
    double window_gpu_ms = 0.0;
    for (size_t i = 0; i < m_views.size(); ++i)
    {
        const bool drawn = !m_headset->window_rests() && (!m_headset->shows_pictures() || i != headset_view());
        const ViewSlot& slot = m_views[i];
        if (drawn)
        {
            window_gpu_ms += slot.renderer->gpu_timer().total_ms() + (slot.stereo ? slot.stereo->picture.gpu_ms() : 0.0);
        }
    }
    m_headset->window_in_stereo = m_stereo->enabled();
    const HeadsetMode::Done done = m_headset->frame(*m_views[headset_view()].view, window_gpu_ms);
    if (m_headset->window_in_stereo != m_stereo->enabled())
    {
        m_stereo->set_enabled(m_headset->window_in_stereo);
    }
    m_reveal_selection = m_reveal_selection || done.selected;
    if (done.open)
    {
        import_file(*done.open, /*replace=*/!done.add);
    }
    return done.draw_window;
}

size_t Application::headset_view() const
{
    const std::shared_ptr<View> view = m_headset_view.lock();
    for (size_t i = 0; view && i < m_views.size(); ++i)
    {
        if (m_views[i].view == view)
        {
            return i;
        }
    }
    return m_active;
}

void Application::toggle_headset()
{
    m_headset_view = active().view;
    m_headset->set_enabled(!m_headset->enabled());
}

void Application::render_views(ImDrawData* draw_data, double& record_ms, double& draw_lists_ms, double& submit_ms)
{
    using clock = std::chrono::steady_clock;
    const clock::time_point lists_start = clock::now();

    m_scene->sync_views(view_pointers());

    std::vector<ViewDrawLists> lists;
    lists.reserve(m_views.size());
    std::vector<RoomItems> rooms; // that somebody with a headset is in
    rooms.reserve(m_views.size());
    for (const ViewSlot& slot : m_views)
    {
        lists.push_back(m_scene->draw_lists(*slot.view, m_selection));
        m_headset->move_parts(lists.back());
        rooms.push_back(m_headset->add_room(*slot.view, lists.back().marks));
    }
    const clock::time_point submit_start = clock::now();
    draw_lists_ms = std::chrono::duration<double, std::milli>(submit_start - lists_start).count();

    // The marks of the view, and the parallax view's grid box as seen from this camera.
    const auto marks = [&](const ViewDrawLists& list, const Camera& eye, const ViewportRenderer& renderer) {
        std::vector<MarkItem> out = list.marks;
        if (const auto box = m_parallax->box(eye, renderer.aspect()))
        {
            out.push_back(*box);
        }
        return out;
    };
    auto record_views = [&](VkCommandBuffer cb) {
        const clock::time_point start = clock::now();
        m_parallax->record(cb);
        for (size_t i = 0; i < m_views.size(); ++i)
        {
            const ViewSlot& slot = m_views[i];
            const bool pictures = m_headset->shows_pictures() && i == headset_view();
            if (m_headset->window_rests() || (pictures && !slot.stereo))
            {
                continue; // nothing is shown there, or the headset's pictures
            }
            const Camera& eye = slot.view->camera;
            if (slot.stereo)
            {
                const std::vector<MarkItem> all_marks = marks(lists[i], eye, *slot.renderer);
                const StereoMode::Shown shown{lists[i], all_marks, slot.view->settings, rooms[i]};
                const StereoMode::Place place = m_stereo->in_window(slot.size.y());
                if (const auto pair = pictures ? m_headset->stereo_pair() : std::nullopt)
                {
                    m_stereo->record_pair(cb, *slot.stereo, *slot.renderer, *pair, shown, place);
                }
                else
                {
                    m_stereo->record(cb, *slot.stereo, *slot.renderer, eye, shown, place,
                                     m_parallax->controller().across(0));
                }
                continue;
            }
            slot.renderer->record(cb, eye.frustum(slot.renderer->aspect()), lists[i].items, lists[i].glyphs,
                                  lists[i].highlight, slot.view->settings, marks(lists[i], eye, *slot.renderer),
                                  rooms[i]);
        }
        record_ms = std::chrono::duration<double, std::milli>(clock::now() - start).count();
    };
    if (m_swapchain)
    {
        m_swapchain->render(draw_data, record_views);
        // the same scene on the other displays of the parallax view
        m_parallax->draw_outputs(
            camera(), static_cast<VkSampleCountFlagBits>(m_app.msaa_samples), *m_stereo,
            [&](VkCommandBuffer cb, const ParallaxMode::Output& output) {
                const ViewDrawLists& l = lists[m_active];
                const std::vector<MarkItem> all_marks = marks(l, output.camera, output.renderer);
                if (output.stereo)
                {
                    m_stereo->record(cb, *output.stereo, output.renderer, output.camera,
                                     {l, all_marks, settings(), rooms[m_active]}, output.place, output.across);
                    return;
                }
                output.renderer.record(cb, output.camera.frustum(output.renderer.aspect()), l.items, l.glyphs,
                                       l.highlight, settings(), all_marks, rooms[m_active]);
            });
    }
    else
    {
        // Offscreen: the "window" is an image (submitted and read back right away).
        const auto size = draw_data->DisplaySize;
        RgbaImage image = m_image_frame->render(uint32_t(size.x), uint32_t(size.y), draw_data, record_views,
                                                window_clear_color);
        if (std::exchange(m_offscreen_capture_requested, false))
        {
            m_offscreen_capture = Swapchain::Capture{image.width, image.height, std::move(image.rgba)};
        }
    }
    submit_ms = std::chrono::duration<double, std::milli>(clock::now() - submit_start).count() - record_ms;
}

namespace
{

// The panel of the first view keeps its ImGui id ("3D Viewport": dock layout, window state), shown
// as "3D View 1" next to others; the others are numbered.
std::string view_window_name(int number, size_t views)
{
    if (number == 1)
    {
        return views > 1 ? std::format("3D View 1###{}", panel_names::viewport) : std::string(panel_names::viewport);
    }
    return std::format("3D View {}", number);
}

} // namespace

void Application::draw_ui()
{
    // Views closed last frame (their images are no longer drawn): free them now.
    if (std::any_of(m_views.begin(), m_views.end(), [](const ViewSlot& v) { return !v.open; }))
    {
        m_vulkan.wait_idle();
        std::erase_if(m_views, [](const ViewSlot& v) { return !v.open; });
        m_active = std::min(m_active, m_views.size() - 1);
    }

    // Reduced: only the 3D view (no menu, no panels); the view's button switches.
    const bool linked = active().view->camera_linked;
    MenuActions actions =
        m_reduced_ui ? MenuActions{}
                     : draw_main_menu({.explode = settings().explode.enabled,
                                       .cameras_linked = linked,
                                       .log = m_show_log,
                                       .parallax = m_parallax->enabled(),
                                       .parallax_box = m_parallax->controller().settings.box,
                                       .parallax_panel = m_parallax->panel_open,
                                       .stereo = m_stereo->enabled(),
                                       .stereo_panel = m_stereo->panel_open,
                                       .headset = m_headset->enabled(),
                                       .headset_panel = m_headset->panel_open,
                                       .monitor_view = m_headset->settings.monitor,
                                       .fullscreen = m_window.fullscreen(),
                                       .layout = m_dock.preset});
    immersive_shortcuts(actions);
    handle_menu_actions(actions, linked);

    for (const auto& path : m_file_dialog.draw())
    {
        import_file(path);
    }

    // Quick Launcher (Ctrl+Space works even in reduced UI mode; Shift+Space toggles explode).
    if (m_reduced_ui)
    {
        if (ImGui::Shortcut(ImGuiMod_Ctrl | ImGuiKey_Space, ImGuiInputFlags_RouteGlobal))
        {
            m_launcher.open();
        }
        if (ImGui::Shortcut(ImGuiMod_Shift | ImGuiKey_Space, ImGuiInputFlags_RouteGlobal))
        {
            settings().explode.toggle();
        }
    }
    {
        ObjectId target_id = 0;
        std::string target_name;
        if (const SelectionItem* primary = m_selection.primary())
        {
            if (const SceneObject* obj = m_scene->find(primary->object))
            {
                target_id = obj->id;
                target_name = obj->name;
            }
        }
        if (target_id == 0 && !m_scene->objects().empty())
        {
            const SceneObject& last = *m_scene->objects().back();
            target_id = last.id;
            target_name = last.name;
        }
        const LauncherResult launched = m_launcher.draw(target_id, target_name);
        if (launched.generated_mesh)
        {
            const bool was_empty = m_scene->objects().empty();
            const ObjectId id =
                m_scene->add_mesh(launched.generated_mesh->first, std::move(launched.generated_mesh->second)).id;
            m_selection.set(SelectionItem::make_object(id));
            update_scene_bounds();
            if (was_empty)
            {
                camera().fit(false);
            }
        }
        else if (!launched.filter_type.empty() && launched.filter_input != 0)
        {
            const ObjectId fid = m_scene->add_filter(launched.filter_type, launched.filter_input);
            if (fid != 0)
            {
                m_selection.set(SelectionItem::make_object(fid));
            }
        }
    }

    std::vector<std::string> view_names;
    for (const ViewSlot& slot : m_views)
    {
        view_names.push_back(view_window_name(slot.number, m_views.size()));
    }
    // Ctrl+H: only the 3D view <-> the full app (also the button in the view), from anywhere
    if (ImGui::Shortcut(ImGuiMod_Ctrl | ImGuiKey_H, ImGuiInputFlags_RouteGlobal))
    {
        m_reduced_ui = !m_reduced_ui;
    }
    draw_dockspace(m_dock, m_reduced_ui, view_names);

    ScenePanelActions scene_actions;
    widgets::PanelKey properties_key = widgets::PanelKey::None;
    if (!m_reduced_ui)
    {
        scene_actions =
            draw_scene_panel(*m_scene, m_selection, settings().highlight.color, m_reveal_selection, view_pointers(), m_active);
        m_reveal_selection = false;
        // Settings before Properties: their tab order (and the front tab of a new layout)
        draw_settings_panel(settings(), *active().renderer, m_vulkan, &m_app);
        const std::string active_label = std::format("3D View {}", active().number);
        properties_key =
            draw_properties_panel(*m_scene, m_selection, active().view.get(),
                                  m_views.size() > 1 ? active_label.c_str() : nullptr);
        m_log_panel.draw(*m_logging.ui, &m_show_log);
    }
    std::optional<ViewportClick> click;
    size_t click_view = 0;
    // "working ..." in the views only once the scene has been busy for a while: short jobs (a step
    // loading, a filter rerunning during playback) would make it flicker
    const auto now = std::chrono::steady_clock::now();
    if (!m_scene->busy())
    {
        m_busy_since.reset();
    }
    else if (!m_busy_since)
    {
        m_busy_since = now;
    }
    const bool busy = m_busy_since && now - *m_busy_since >= std::chrono::duration<double>(JobProgress::show_after_seconds());
    const std::vector<JobProgress::Snapshot> jobs = m_scene->jobs();
    for (size_t i = 0; i < m_views.size(); ++i)
    {
        ViewSlot& slot = m_views[i];
        const std::string name = view_names[i];
        ViewportPanelState state{busy,
                                 i == 0 ? jobs : std::vector<JobProgress::Snapshot>{}, // progress bars once
                                 m_scene.get(),
                                 m_scene->colored_object(*slot.view, m_selection),
                                 m_scene->time_object(*slot.view, m_selection),
                                 &m_scene->timeline(),
                                 &slot.labels,
                                 &m_reduced_ui};
        state.window_name = name.c_str();
        state.open = m_views.size() > 1 ? &slot.open : nullptr; // the last view cannot be closed
        state.view = slot.view.get();
        state.frame_rate = !m_image_frame;
        state.parallax = m_parallax->enabled();
        state.stereo = m_stereo->enabled();
        state.stereo_picture = slot.stereo ? &slot.stereo->picture : nullptr;
        state.glasses = slot.stereo ? std::optional(m_stereo->window_mix()) : std::nullopt;
        state.headset = m_headset->enabled();
        state.resting = m_headset->window_rests();
        if (i == headset_view())
        {
            state.pictures = slot.stereo ? std::array<ImTextureID, 2>{} : m_headset->pictures(); // (or as one)
            state.other_picture = m_headset->shows_pictures();
            state.picture_aspect = m_headset->picture_aspect();
            state.picture_part = ImVec2(m_headset->picture_part().x(), m_headset->picture_part().y());
            state.caption = m_headset->caption();
        }
        if (slot.stereo && m_stereo->testing())
        {
            state.other_picture = true;
            state.caption = m_stereo->caption();
        }
        if (state.caption.empty() && m_depth_note > 0.0f)
        {
            state.caption = depth_note(slot.stereo.get());
        }
        const ViewportPanelResult viewport =
            draw_viewport_panel(*slot.renderer, slot.view->camera, slot.view->settings, state);
        if (viewport.focused)
        {
            m_active = i;
        }
        if (viewport.moved_out != 0.0f)
        {
            move_out(viewport.moved_out);
        }
        if (viewport.toggle_parallax)
        {
            m_parallax->set_enabled(!m_parallax->enabled());
        }
        if (viewport.toggle_stereo)
        {
            m_stereo->set_enabled(!m_stereo->enabled());
        }
        if (viewport.toggle_headset)
        {
            toggle_headset();
        }
        if (viewport.open_file)
        {
            m_file_dialog.open();
        }
        if (viewport.open_launcher)
        {
            m_launcher.open();
        }
        if (const auto& request = viewport.set_time_step)
        {
            if (request->first == 0)
            {
                m_scene->set_timeline_step(request->second);
            }
            else
            {
                m_scene->set_time_step(request->first, request->second);
            }
        }
        if (const auto& request = viewport.set_lock_range)
        {
            m_scene->set_lock_color_range(request->first, request->second, view_pointers());
        }
        if (viewport.key != widgets::PanelKey::None)
        {
            m_active = i; // the camera keys act on this view
            handle_panel_key(viewport.key);
        }
        update_id_labels(slot, viewport);
        slot.origin = viewport.view_origin;
        slot.size = viewport.view_size;
        slot.legend_strip = viewport.legend_strip;
        if (viewport.click)
        {
            click = viewport.click;
            click_view = i;
        }
    }
    sync_linked_cameras();
    m_parallax->draw_ui(!m_reduced_ui);
    m_stereo->draw_ui(!m_reduced_ui, {.parallax = m_parallax->enabled(),
                                      .headset = m_headset->enabled(),
                                      .behind_glass = m_parallax->enabled() && !m_headset->enabled()
                                                          ? &m_parallax->controller().settings.behind
                                                          : nullptr,
                                      .viewer_distance = m_parallax->controller().settings.rest_distance,
                                      .seen_distance = seen_distance(),
                                      .figures = active().stereo ? active().stereo->figures : StereoFigures{}});
    m_headset->draw_ui(!m_reduced_ui);

    focus_viewport_once(m_dock, view_names.front());

    if (click)
    {
        m_active = click_view;
        handle_click(m_views[click_view], *click);
    }

    handle_scene_actions(scene_actions);
    // Selection shortcuts in the Scene or Properties panel (camera keys: the active view).
    handle_panel_key(scene_actions.key);
    handle_panel_key(properties_key);
}

void Application::handle_menu_actions(const MenuActions& actions, bool linked)
{
    if (actions.new_view)
    {
        add_view(std::make_shared<View>(*active().view)); // same camera, settings and per-view coloring
        m_active = m_views.size() - 1;
    }
    if (actions.toggle_camera_link)
    {
        for (ViewSlot& slot : m_views)
        {
            slot.view->camera_linked = !linked;
        }
    }
    if (actions.open_file)
    {
        m_file_dialog.open();
    }
    if (actions.open_launcher)
    {
        m_launcher.open();
    }
    if (actions.close_all)
    {
        m_scene->clear();
        m_selection.clear();
    }
    if (actions.exit)
    {
        m_window.request_close();
    }
    if (actions.toggle_explode)
    {
        settings().explode.toggle();
    }
    if (actions.toggle_log)
    {
        m_show_log = !m_show_log;
    }
    if (actions.toggle_parallax)
    {
        m_parallax->set_enabled(!m_parallax->enabled());
    }
    if (actions.toggle_parallax_box)
    {
        m_parallax->toggle_box();
    }
    if (actions.toggle_parallax_panel)
    {
        m_parallax->panel_open = !m_parallax->panel_open;
    }
    if (actions.toggle_stereo)
    {
        m_stereo->set_enabled(!m_stereo->enabled());
    }
    if (actions.swap_eyes)
    {
        m_stereo->swap_eyes();
    }
    if (actions.toggle_stereo_panel)
    {
        m_stereo->panel_open = !m_stereo->panel_open;
    }
    if (actions.toggle_headset)
    {
        toggle_headset();
    }
    if (actions.toggle_headset_panel)
    {
        m_headset->panel_open = !m_headset->panel_open;
    }
    if (actions.next_monitor_view)
    {
        m_headset->next_monitor_view();
    }
    if (actions.monitor_view)
    {
        m_headset->settings.monitor = *actions.monitor_view;
    }
    if (actions.toggle_fullscreen)
    {
        m_window.set_fullscreen(!m_window.fullscreen());
    }
    if (actions.reset_layout)
    {
        m_dock.preset = *actions.reset_layout;
        m_dock.built = false;
    }
    if (actions.fit_view)
    {
        camera().fit();
    }
    if (actions.focus_selection)
    {
        focus_selection();
    }
    if (actions.center_selection)
    {
        center_on_selection();
    }
    if (actions.only_view)
    {
        m_reduced_ui = true;
    }
    if (actions.view_preset)
    {
        camera().set_view(*actions.view_preset);
    }
}

std::vector<ParallaxMode::View> Application::parallax_views()
{
    const ImVec2 window = ImGui::GetMainViewport()->Pos;
    std::vector<ParallaxMode::View> views;
    views.reserve(m_views.size());
    for (ViewSlot& slot : m_views)
    {
        views.push_back({&slot.view->camera, slot.origin - Eigen::Vector2f(window.x, window.y), slot.size});
    }
    return views;
}

void Application::move_out(float steps)
{
    if (m_parallax->enabled() && !m_headset->enabled())
    {
        m_parallax->move_out(steps);
    }
    else if (m_stereo->enabled())
    {
        m_stereo->move_out(steps);
    }
    m_depth_note = 2.0f;
}

std::string Application::depth_note(const StereoView* stereo) const
{
    const parallax::ParallaxSettings& settings = m_parallax->controller().settings;
    if (stereo)
    {
        return stereo_depth_text(stereo->figures, m_stereo->viewer_distance(seen_distance(), settings.rest_distance));
    }
    return m_parallax->enabled() ? std::format("Behind the glass: {:.2f}", settings.behind) : std::string();
}

std::optional<float> Application::seen_distance() const
{
    // (with VR on, the camera sees the person with the headset, not those who watch the display)
    return m_parallax->enabled() && !m_headset->enabled() ? m_parallax->controller().seen_distance() : std::nullopt;
}

void Application::sync_linked_cameras()
{
    // Linked cameras follow the view the user works in.
    if (!active().view->camera_linked)
    {
        return;
    }
    const Camera& lead = camera();
    for (ViewSlot& slot : m_views)
    {
        Camera& c = slot.view->camera;
        if (&c != &lead && slot.view->camera_linked)
        {
            c.go_to(lead);
        }
    }
}

void Application::handle_scene_actions(const ScenePanelActions& actions)
{
    if (actions.focus)
    {
        focus_object(*actions.focus);
    }
    if (actions.focus_selection)
    {
        focus_selection();
    }
    if (actions.remove)
    {
        for (ObjectId id : m_scene->dependents(*actions.remove))
        {
            m_selection.remove_object(id);
        }
        m_scene->remove(*actions.remove);
    }
    if (actions.add_filter)
    {
        const ObjectId id = m_scene->add_filter(actions.add_filter->type, actions.add_filter->input);
        if (id)
        {
            m_selection.set(SelectionItem::make_object(id)); // show its parameters
        }
    }
}

void Application::update_id_labels(ViewSlot& slot, const ViewportPanelResult& viewport)
{
    const RenderSettings& settings = slot.view->settings;
    std::optional<Eigen::Vector2f> mouse = viewport.hover;
    if (m_batch_mouse)
    {
        mouse = m_batch_mouse->cwiseProduct(viewport.view_size);
    }
    const auto scope = settings.labels.scope;
    const bool has_selected_cells =
        std::any_of(m_selection.items.begin(), m_selection.items.end(),
                    [](const SelectionItem& i) { return i.kind == SelectionItem::Kind::Cell; });
    // (with a headset on, the view may show its labels, or its pictures)
    const bool others = m_headset->shows_labels(*slot.view) || m_headset->window_rests() ||
                        (m_headset->shows_pictures() && slot.view == m_views[headset_view()].view);
    const bool nothing_to_show = !settings.labels.any() || others ||
                                 (scope == IdLabelSettings::Scope::SelectionOnly && !has_selected_cells) ||
                                 (scope == IdLabelSettings::Scope::SelectionAndHover && !has_selected_cells && !mouse);
    if (nothing_to_show)
    {
        slot.labels = {};
        slot.label_cache = {};
        return;
    }
    std::vector<LabelSource> sources = m_scene->label_sources(*slot.view);
    m_headset->move_parts(sources);
    IdLabelRequest request;
    request.camera = &slot.view->camera;
    request.viewport = viewport.view_size;
    request.mouse = mouse;
    request.selection = m_selection.items;
    request.sources = sources;
    request.shrink = 1.0f - settings.explode_value();
    request.settings = &settings.labels;
    request.transparent = settings.surface_opacity < 1.0f || !settings.show_surface;
    const ImVec2 glyph = ImGuiLayer::label_font()->CalcTextSizeA(100.0f, FLT_MAX, 0.0f, "0000");
    request.glyph_width = glyph.x / 400.0f;
    request.glyph_height = glyph.y / 100.0f;
    request.inspect_line_height = ImGui::GetTextLineHeight(); // draw_inspect_card()
    if (slot.label_cache.changed(request))
    {
        slot.labels = compute_id_labels(request);
        m_labels_ms_this_frame = slot.labels.milliseconds;
    }
}

void Application::update_scene_bounds()
{
    for (ViewSlot& slot : m_views)
    {
        // What the view shows; everything if it shows nothing (near / far planes stay sane).
        if (const auto bounds = m_scene->bounds_or_all(slot.view.get()))
        {
            slot.view->camera.set_scene_bounds(bounds->first, bounds->second);
        }
    }
}

std::vector<View*> Application::view_pointers(size_t first) const
{
    std::vector<View*> views;
    views.reserve(m_views.size());
    for (const ViewSlot& slot : m_views)
    {
        views.push_back(slot.view.get());
    }
    std::rotate(views.begin(), views.begin() + ptrdiff_t(first), views.begin() + ptrdiff_t(first) + 1);
    return views;
}

RenderSettings Application::merged_settings() const
{
    const std::vector<View*> views = view_pointers(m_active);
    return merge_view_settings(std::vector<const View*>(views.begin(), views.end()));
}

std::unique_ptr<ViewportRenderer> Application::make_renderer() const
{
    auto renderer =
        std::make_unique<ViewportRenderer>(m_vulkan, static_cast<VkSampleCountFlagBits>(m_app.msaa_samples));
    if (m_swapchain) // (images for files are exact)
    {
        renderer->set_max_sorting_ms(ViewportRenderer::window_sorting_ms);
    }
    return renderer;
}

void Application::add_view(std::shared_ptr<View> view)
{
    ViewSlot slot;
    slot.view = std::move(view);
    slot.renderer = make_renderer();
    slot.number = m_next_view_number++;
    m_views.push_back(std::move(slot));
}

void Application::focus_object(ObjectId id)
{
    if (const SceneObject* obj = m_scene->find(id); obj && obj->info.bounds.valid())
    {
        camera().frame(obj->world_center(), obj->world_radius());
    }
}

void Application::focus_selection()
{
    if (const auto bounds = m_scene->selection_bounds(m_selection))
    {
        camera().frame(bounds->first, bounds->second);
    }
    else
    {
        camera().fit();
    }
}

void Application::handle_panel_key(widgets::PanelKey key)
{
    switch (key)
    {
    case widgets::PanelKey::Focus:
        focus_selection();
        break;
    case widgets::PanelKey::Center:
        center_on_selection();
        break;
    case widgets::PanelKey::FitAll:
        camera().fit();
        break;
    case widgets::PanelKey::SelectAll:
        select_all();
        break;
    case widgets::PanelKey::Delete:
        delete_selected_objects();
        break;
    case widgets::PanelKey::None:
        break;
    }
}

void Application::select_all()
{
    SelectAllSource source;
    for (const auto& obj : m_scene->objects())
    {
        if (active().view->shows(obj->id, obj->visible))
        {
            source.objects.push_back(obj->id);
        }
    }
    source.num_blocks = [this](ObjectId id) {
        const SceneObject* obj = m_scene->find(id);
        return obj ? static_cast<uint32_t>(obj->info.blocks.size()) : 0u;
    };
    source.num_cells = [this](ObjectId id, uint32_t block) -> uint64_t {
        const SceneObject* obj = m_scene->find(id);
        return obj && block < obj->info.blocks.size() ? obj->info.blocks[block].num_cells : 0;
    };
    // a per-cell selection costs every frame (highlight): large blocks are selected as a block
    constexpr uint64_t max_cells = 100'000;
    if (!viewer::select_all(m_selection, source, max_cells))
    {
        viewer_log.info("Ctrl+A: more than {} cells in the block, selected the block instead", max_cells);
    }
    m_reveal_selection = true;
}

void Application::delete_selected_objects()
{
    // Delete: like Remove in the Scene panel, for every selected object (blocks / cells: nothing)
    std::vector<ObjectId> remove;
    for (const SelectionItem& item : m_selection.items)
    {
        if (item.kind == SelectionItem::Kind::Object)
        {
            remove.push_back(item.object);
        }
    }
    for (ObjectId id : remove)
    {
        if (!m_scene->contains(id))
        {
            continue; // already gone with an object it depended on
        }
        for (ObjectId dependent : m_scene->dependents(id))
        {
            m_selection.remove_object(dependent);
        }
        m_scene->remove(id);
    }
}

void Application::center_on_selection()
{
    if (const auto bounds = m_scene->selection_bounds(m_selection))
    {
        camera().center_on(bounds->first);
    }
    else
    {
        camera().center_on(camera().scene_center);
    }
}

void Application::add_uv_sphere()
{
    // Generated with mesh_proc; goes through the same pipeline as imported files.
    proc::Mesh64 sphere = proc::gen::uv_sphere(48, 24);
    m_scene->add_mesh("UV sphere", std::move(sphere));
    update_scene_bounds();
    camera().fit(false);
}

void Application::import_file(const std::filesystem::path& path, bool replace)
{
    m_scene->import_file(path, replace);
    m_fit_pending = true;
}

Picker& Application::active_picker()
{
    if (settings().pick_method == PickMethod::GpuIdBuffer)
    {
        return *m_gpu_picker;
    }
    return m_ray_picker;
}

void Application::handle_click(ViewSlot& slot, const ViewportClick& click)
{
    ViewDrawLists shown;
    shown.items = m_scene->draw_items(*slot.view);
    m_headset->move_parts(shown);
    const std::vector<DrawItem>& items = shown.items;
    PickRequest request;
    request.pixel = click.pixel;
    request.viewport = click.viewport;
    request.camera = &slot.view->camera;
    request.items = items;
    request.shrink = 1.0f - slot.view->settings.explode_value();

    Picker& picker = active_picker();
    const PickResult result = picker.pick(request);

    auto describe = [this](const std::optional<PickHit>& hit) -> std::string {
        if (!hit)
        {
            return "nothing";
        }
        const SceneObject* obj = m_scene->find(hit->object);
        const std::string& block =
            obj && hit->block < obj->info.blocks.size() ? obj->info.blocks[hit->block].name : std::string("?");
        return std::format("{} / {} / cell {}", obj ? obj->name : "?", block, hit->cell);
    };
    viewer_log.info("Pick ({}): {} in {:.3f} ms", picker.name(), describe(result.hit), result.milliseconds);

    // Optional cross-check: both methods must agree (educational / debugging aid).
    if (settings().pick_compare)
    {
        Picker& other = &picker == &m_ray_picker ? static_cast<Picker&>(*m_gpu_picker) : m_ray_picker;
        const PickResult check = other.pick(request);
        const bool same =
            check.hit.has_value() == result.hit.has_value() &&
            (!check.hit || (check.hit->object == result.hit->object && check.hit->block == result.hit->block &&
                            check.hit->cell == result.hit->cell));
        if (same)
        {
            viewer_log.info("Pick ({}): same result in {:.3f} ms", other.name(), check.milliseconds);
        }
        else
        {
            viewer_log.warning("Pick ({}): {} in {:.3f} ms - differs (e.g. a click exactly on an edge between faces)",
                               other.name(), describe(check.hit), check.milliseconds);
        }
    }

    const Selection before = m_selection;
    apply_pick(m_selection, result.hit, click.modifiers);
    if (m_selection != before)
    {
        m_reveal_selection = true;
    }
}

} // namespace mesh_tools::viewer

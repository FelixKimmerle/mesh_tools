#include "application.hpp"

#include <cfloat>

#include "core/generators/surface_generators.hpp"
#include "platform/paths.hpp"
#include "render/png.hpp"
#include "ui/dock_layout.hpp"
#include "ui/properties_panel.hpp"
#include "ui/scene_panel.hpp"
#include "ui/settings_panel.hpp"
#include "ui/viewport_panel.hpp"
#include "viewer_log.hpp"

#include <imgui.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <format>
#include <stdexcept>
#include <string>
#include <string_view>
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
        logging::FileSink::timestamped_path(executable_dir() / "logs", "mesh_viewer"));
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
      m_view(session ? session->view : std::make_shared<View>()), m_camera(m_view->camera),
      m_settings(m_view->settings), m_selection(session ? session->selection : m_own_selection),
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
    int width = 0, height = 0;
    m_window.framebuffer_size(width, height);
    m_swapchain = std::make_unique<Swapchain>(m_vulkan, m_window.create_surface(m_vulkan.instance()), width, height);
    m_swapchain->set_clear_color(window_clear_color);
    m_window.show();

    m_imgui = std::make_unique<ImGuiLayer>(m_window, m_vulkan, *m_swapchain);
    m_renderer = std::make_unique<ViewportRenderer>(m_vulkan);
    m_scene = session ? session->scene : std::make_shared<Scene>(m_vulkan);
    m_gpu_picker = std::make_unique<GpuPicker>(m_vulkan);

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
    m_settings.labels.nodes = config.labels.find("nodes") != std::string::npos;
    m_settings.labels.edges = config.labels.find("edges") != std::string::npos;
    m_settings.labels.faces = config.labels.find("faces") != std::string::npos;
    m_settings.labels.elements =
        config.labels.find("cells") != std::string::npos || config.labels.find("elements") != std::string::npos;
    if (config.labels_everywhere)
    {
        m_settings.labels.scope = IdLabelSettings::Scope::Everywhere;
    }
    if (config.labels_element)
    {
        m_settings.labels.hover_target = IdLabelSettings::Target::WholeElement;
    }
    m_pending_select_cells = config.select_cells;
    m_batch_mouse = config.mouse;
    m_pending_zoom = config.zoom;
    m_pending_focus = config.focus;
    m_settings.show_nodes = config.show_nodes;
    m_settings.tint_back_faces = config.tint_back_faces;
    if (config.explode)
    {
        m_settings.explode.toggle();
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

Application::~Application()
{
    m_vulkan.wait_idle();
}

int Application::run()
{
    while (!m_window.should_close())
    {
        frame();
    }
    viewer_log.info("Shutting down");
    return 0;
}

void Application::handle_event(const SDL_Event& event)
{
    if (event.type == SDL_EVENT_KEY_DOWN && event.key.key == SDLK_F12)
    {
        m_screenshot_requested = true;
    }
    // ESC clears the selection first and quits on a second press, unless the user
    // is typing or ESC is meant for the file dialog.
    if (event.type == SDL_EVENT_KEY_DOWN && event.key.key == SDLK_ESCAPE && !ImGui::GetIO().WantTextInput &&
        !m_file_dialog.is_open())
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

    m_window.poll_events();

    if (m_window.is_minimized())
    {
        SDL_Delay(10);
        return;
    }

    int width = 0, height = 0;
    m_window.framebuffer_size(width, height);
    m_swapchain->update(width, height);
    end_phase(Benchmark::Events);

    // Pick up finished background jobs (imports, exploded geometry).
    const std::vector<ObjectId> added = m_scene->update(m_settings);
    update_scene_bounds();
    if (!added.empty() && m_fit_pending)
    {
        m_camera.fit();
        m_fit_pending = m_scene->pending_imports() > 0;
    }
    std::erase_if(m_selection.items, [this](const SelectionItem& i) { return !m_scene->contains(i.object); });
    if (!m_first_loaded && !added.empty())
    {
        m_first_loaded = added.front();
        if (SceneObject* obj = m_scene->find(m_first_loaded))
        {
            if (m_lock_color_range && obj->time_series)
            {
                obj->time_series->lock_color_range = true;
            }
            for (const uint64_t cell_id : std::exchange(m_pending_select_cells, {}))
            {
                if (obj->mesh && !obj->mesh->cell_blocks.empty() &&
                    cell_id < proc::num_cells(obj->mesh->cell_blocks[0]))
                {
                    m_selection.items.push_back(SelectionItem::make_cell(m_first_loaded, 0, cell_id));
                }
                else
                {
                    viewer_log.warning("{}: --select-cell {} out of range", obj->name, cell_id);
                }
            }
        }
    }
    if (m_first_loaded && !m_pending_color.empty())
    {
        if (SceneObject* obj = m_scene->find(m_first_loaded))
        {
            if (const FieldInfo* f = obj->info.find_field(true, m_pending_color))
            {
                obj->set_color_by(FieldAssociation::Point, f->name, f->components == 1 ? 0 : magnitude_component);
            }
            else if (const FieldInfo* cf = obj->info.find_field(false, m_pending_color))
            {
                obj->set_color_by(FieldAssociation::Cell, cf->name, cf->components == 1 ? 0 : magnitude_component);
            }
            else
            {
                viewer_log.warning("{}: --color field '{}' not found", obj->name, m_pending_color);
            }
        }
        m_pending_color.clear();
    }
    // --harmonic after --color, so the fixed range is the one of the colored field
    if (m_first_loaded && m_pending_harmonic > 0 && m_pending_color.empty())
    {
        if (SceneObject* obj = m_scene->find(m_first_loaded))
        {
            if (!m_scene->animate_harmonic(m_first_loaded, m_pending_harmonic))
            {
                viewer_log.warning("{}: --harmonic: no complex fields to animate", obj->name);
            }
            else if (m_pending_step || !m_batch_screenshot.empty())
            {
                obj->time_series->playing = false; // a scripted step / screenshot shows one step
                m_scene->timeline().playing = false;
            }
        }
        m_pending_harmonic = 0;
    }
    advance_filter_chain(added);
    // Apply --step once the initial mesh and any chained filters have run at least once, so switching
    // to step > 0 exercises the live step-change + downstream filter re-run path.
    const FilterNode* last_filter = m_chain_filter ? m_scene->find_filter(m_chain_filter) : nullptr;
    const bool chain_done = !last_filter || (!last_filter->running() && !last_filter->ran_input_versions.empty());
    if (m_pending_step && m_first_loaded && m_filter_chain.empty() && chain_done && !m_scene->busy())
    {
        const size_t step = *m_pending_step;
        m_pending_step.reset();
        if (SceneObject* obj = m_scene->find(m_first_loaded); obj && obj->has_time_series())
        {
            if (m_lock_color_range)
            {
                obj->time_series->lock_color_range = true;
            }
            if (m_scene->set_time_step(m_first_loaded, step))
            {
                m_settled_frames = 0;
            }
        }
    }

    // Animations (delta time of the previous frame).
    const float dt = ImGui::GetIO().DeltaTime;
    if (m_pending_focus && !m_fit_pending && !m_camera.animating() && !m_scene->objects().empty())
    {
        focus_selection();
        m_pending_focus = false;
    }
    if (m_pending_zoom != 0.0f && !m_pending_focus && !m_fit_pending && !m_camera.animating() &&
        !m_scene->objects().empty())
    {
        m_camera.zoom(m_pending_zoom);
        m_pending_zoom = 0.0f;
    }
    if (m_benchmark && m_benchmark_running)
    {
        m_camera.orbit(4.0f, 0.0f); // a different view every frame: nothing can be reused
    }
    const bool ts_playing = m_scene->update_time_series(dt);
    const bool camera_moving = m_camera.update(dt);
    const bool animating = m_settings.explode.update(dt) || camera_moving || ts_playing;
    end_phase(Benchmark::SceneJobs);

    m_imgui->begin_frame();
    draw_ui();
    ImDrawData* draw_data = m_imgui->end_frame();
    end_phase(Benchmark::Ui);
    phase_ms[Benchmark::Labels] = std::exchange(m_labels_ms_this_frame, 0.0);
    phase_ms[Benchmark::Ui] -= phase_ms[Benchmark::Labels];

    if (draw_data)
    {
        const std::vector<DrawItem> items = m_scene->draw_items(m_settings);
        const std::vector<GlyphDrawItem> glyphs = m_scene->glyph_draw_items();
        const std::vector<HighlightItem> highlight = m_scene->highlight_items(m_selection, m_settings);
        end_phase(Benchmark::DrawLists);
        double record_ms = 0.0;
        m_swapchain->render(draw_data, [&](VkCommandBuffer cb) {
            const clock::time_point start = clock::now();
            m_renderer->record(cb, m_camera, items, glyphs, highlight, m_settings);
            record_ms = std::chrono::duration<double, std::milli>(clock::now() - start).count();
        });
        end_phase(Benchmark::Submit);
        phase_ms[Benchmark::Record] = record_ms;
        phase_ms[Benchmark::Submit] -= record_ms;
    }
    m_imgui->render_platform_windows();
    if (draw_data)
    {
        m_swapchain->present();
    }
    end_phase(Benchmark::Present);
    handle_screenshots(animating);
    update_benchmark(animating, phase_ms,
                     std::chrono::duration<double, std::milli>(clock::now() - frame_start).count());
}

bool Application::is_settled(bool animating) const
{
    return !animating && !m_scene->busy() && !m_fit_pending && m_filter_chain.empty() && m_pending_zoom == 0.0f && !m_pending_focus &&
           !m_pending_step.has_value() && m_pending_color.empty();
}

void Application::update_benchmark(bool animating, const std::array<double, Benchmark::num_phases>& phase_ms,
                                   double frame_ms)
{
    if (!m_benchmark)
    {
        return;
    }
    if (!m_benchmark_running)
    {
        // Start once everything is loaded, like the batch screenshot.
        m_benchmark_settled = is_settled(animating) ? m_benchmark_settled + 1 : 0;
        if (m_benchmark_settled >= 10)
        {
            m_benchmark_running = true;
        }
        return;
    }
    m_benchmark->add_frame(phase_ms, frame_ms, m_renderer->gpu_timer());
    if (!m_benchmark->finished())
    {
        return;
    }
    size_t triangles = 0;
    for (const DrawItem& item : m_scene->draw_items(m_settings))
    {
        if (item.faces)
        {
            triangles += item.faces->triangle_count();
        }
    }
    const Eigen::Vector2f view = m_renderer->size();
    m_benchmark->report(std::format("{}x{} px, {} triangles{}{}{}", int(view.x()), int(view.y()), triangles,
                                    m_settings.explode.enabled ? ", exploded" : "",
                                    m_settings.show_nodes ? ", nodes" : "",
                                    m_settings.labels.needs_topology() ? ", labels" : ""));
    m_benchmark.reset();
    m_window.request_close();
}

void Application::handle_screenshots(bool animating)
{
    // A capture requested last frame: the window image of the frame just rendered.
    if (auto capture = m_swapchain->take_capture())
    {
        save_screenshot(*capture, m_screenshot_path);
        if (m_screenshot_quit)
        {
            m_window.request_close();
        }
        return;
    }
    if (m_screenshot_requested)
    {
        m_screenshot_requested = false;
        const auto now = std::chrono::system_clock::now();
        const auto dir = executable_dir() / "screenshots";
        std::filesystem::create_directories(dir);
        m_screenshot_path =
            dir / std::format("mesh_viewer_{:%Y-%m-%d_%H-%M-%S}.png", std::chrono::floor<std::chrono::seconds>(now));
        m_swapchain->request_capture();
    }
    if (m_batch_screenshot.empty() || m_screenshot_quit)
    {
        return;
    }
    // Some time after everything settled: the last results are uploaded and drawn, and the
    // mesh has come into view (frames alone are too short at a few hundred FPS).
    const bool settled = is_settled(animating);
    const auto now = std::chrono::steady_clock::now();
    if (settled && m_settled_frames == 0)
    {
        m_settled_since = now;
    }
    m_settled_frames = settled ? m_settled_frames + 1 : 0;
    if (m_settled_frames < 5 || now - m_settled_since < std::chrono::milliseconds(150))
    {
        return;
    }
    m_screenshot_path = m_batch_screenshot;
    m_screenshot_quit = true;
    m_swapchain->request_capture();
}

void Application::advance_filter_chain(const std::vector<ObjectId>& added)
{
    if (m_filter_chain.empty())
    {
        return;
    }
    if (!m_chain_input && !m_chain_filter && !added.empty())
    {
        m_chain_input = added.front(); // the first loaded mesh
    }
    if (const FilterNode* last = m_scene->find_filter(m_chain_filter))
    {
        m_chain_input = last->outputs.empty() ? 0 : last->outputs.front(); // 0 until it has run
    }
    if (!m_chain_input)
    {
        return;
    }
    m_chain_filter = m_scene->add_filter(m_filter_chain.front(), m_chain_input);
    m_chain_input = 0;
    m_filter_chain.erase(m_filter_chain.begin());
    if (!m_chain_filter)
    {
        m_filter_chain.clear(); // unknown type (logged): stop the chain
    }
}

void Application::save_screenshot(const Swapchain::Capture& capture, const std::filesystem::path& path)
{
    // The 3D view with its overlays (labels, legends, toolbar): crop the window image to it.
    const ImVec2 scale = ImGui::GetIO().DisplayFramebufferScale;
    const ImVec2 window = ImGui::GetMainViewport()->Pos;
    const int x0 = std::clamp(int((m_view_origin.x() - window.x) * scale.x), 0, int(capture.width));
    const int y0 = std::clamp(int((m_view_origin.y() - window.y) * scale.y), 0, int(capture.height));
    const float width = m_view_size.x() + m_legend_strip; // the 3D view with its legend strip
    const int x1 = std::clamp(int((m_view_origin.x() + width - window.x) * scale.x), x0, int(capture.width));
    const int y1 = std::clamp(int((m_view_origin.y() + m_view_size.y() - window.y) * scale.y), y0, int(capture.height));
    std::vector<uint8_t> pixels;
    pixels.reserve(size_t(x1 - x0) * size_t(y1 - y0) * 4);
    for (int y = y0; y < y1; ++y)
    {
        const auto row = capture.rgba.begin() + (size_t(y) * capture.width + x0) * 4;
        pixels.insert(pixels.end(), row, row + size_t(x1 - x0) * 4);
    }
    if (!pixels.empty() && write_png(path, uint32_t(x1 - x0), uint32_t(y1 - y0), pixels))
    {
        viewer_log.info("Screenshot saved: {}", path.string());
    }
    else
    {
        viewer_log.error("Screenshot failed: {}", path.string());
    }
}

void Application::draw_ui()
{
    // Reduced: only the 3D view (no menu, no panels); the view's button switches.
    const MenuActions actions =
        m_reduced_ui ? MenuActions{} : draw_main_menu(m_menu_state, m_settings.explode.enabled);
    if (actions.open_file)
    {
        m_file_dialog.open();
    }
    if (actions.add_uv_sphere)
    {
        add_uv_sphere();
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
        m_settings.explode.toggle();
    }
    if (actions.fit_view)
    {
        m_camera.fit();
    }
    if (actions.focus_selection)
    {
        focus_selection();
    }
    if (actions.view_preset)
    {
        m_camera.set_view(*actions.view_preset);
    }

    if (auto path = m_file_dialog.draw())
    {
        import_file(*path);
    }

    draw_dockspace(m_dock, m_reduced_ui);

    ScenePanelActions scene_actions;
    if (!m_reduced_ui)
    {
        scene_actions = draw_scene_panel(*m_scene, m_selection, m_settings.highlight.color, m_reveal_selection);
        m_reveal_selection = false;
        draw_properties_panel(*m_scene, m_selection);
        draw_settings_panel(m_settings, *m_renderer, m_vulkan);
        m_log_panel.draw(*m_logging.ui);
    }
    // The coloring toolbar acts on the selected object (or the only one).
    SceneObject* active = m_selection.primary() ? m_scene->find(m_selection.primary()->object) : nullptr;
    if (!active && m_scene->objects().size() == 1)
    {
        active = m_scene->objects().front().get();
    }
    SceneObject* time_object = active && active->has_time_series() ? active : m_scene->first_time_series_object();
    const ViewportPanelResult viewport =
        draw_viewport_panel(*m_renderer, m_camera, m_settings,
                            {m_scene->busy(), m_scene->jobs(), m_scene.get(), active, time_object,
                             &m_scene->timeline(), &m_labels, &m_reduced_ui});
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
    if (viewport.focus_selection)
    {
        focus_selection();
    }
    update_id_labels(viewport);
    m_view_origin = viewport.view_origin;
    m_view_size = viewport.view_size;
    m_legend_strip = viewport.legend_strip;

    if (m_menu_state.show_imgui_demo)
    {
        ImGui::ShowDemoWindow(&m_menu_state.show_imgui_demo);
    }

    focus_viewport_once(m_dock);

    if (viewport.click)
    {
        handle_click(*viewport.click);
    }

    if (scene_actions.focus)
    {
        focus_object(*scene_actions.focus);
    }
    if (scene_actions.focus_selection)
    {
        focus_selection();
    }
    if (scene_actions.remove)
    {
        for (ObjectId id : m_scene->dependents(*scene_actions.remove))
        {
            m_selection.remove_object(id);
        }
        m_scene->remove(*scene_actions.remove);
    }
    if (scene_actions.add_filter)
    {
        const ObjectId id = m_scene->add_filter(scene_actions.add_filter->type, scene_actions.add_filter->input);
        if (id)
        {
            m_selection.set(SelectionItem::make_object(id)); // show its parameters
        }
    }
}

void Application::update_id_labels(const ViewportPanelResult& viewport)
{
    std::optional<Eigen::Vector2f> mouse = viewport.hover;
    if (m_batch_mouse)
    {
        mouse = m_batch_mouse->cwiseProduct(viewport.view_size);
    }
    const auto scope = m_settings.labels.scope;
    const bool has_selected_cells =
        std::any_of(m_selection.items.begin(), m_selection.items.end(),
                    [](const SelectionItem& i) { return i.kind == SelectionItem::Kind::Cell; });
    const bool nothing_to_show = !m_settings.labels.any() ||
                                 (scope == IdLabelSettings::Scope::SelectionOnly && !has_selected_cells) ||
                                 (scope == IdLabelSettings::Scope::SelectionAndHover && !has_selected_cells && !mouse);
    if (nothing_to_show)
    {
        m_labels = {};
        m_label_cache = {};
        return;
    }
    const std::vector<LabelSource> sources = m_scene->label_sources(m_settings);
    IdLabelRequest request;
    request.camera = &m_camera;
    request.viewport = viewport.view_size;
    request.mouse = mouse;
    request.selection = m_selection.items;
    request.sources = sources;
    request.shrink = 1.0f - m_settings.explode_value();
    request.settings = &m_settings.labels;
    request.transparent = m_settings.surface_opacity < 1.0f || !m_settings.show_surface;
    const ImVec2 glyph = ImGuiLayer::label_font()->CalcTextSizeA(100.0f, FLT_MAX, 0.0f, "0000");
    request.glyph_width = glyph.x / 400.0f;
    request.glyph_height = glyph.y / 100.0f;
    if (m_label_cache.changed(request))
    {
        m_labels = compute_id_labels(request);
        m_labels_ms_this_frame = m_labels.milliseconds;
    }
}

void Application::update_scene_bounds()
{
    if (const auto bounds = m_scene->bounds())
    {
        m_camera.set_scene_bounds(bounds->first, bounds->second);
    }
}

void Application::focus_object(ObjectId id)
{
    if (const SceneObject* obj = m_scene->find(id); obj && obj->info.bounds.valid())
    {
        m_camera.frame(obj->world_center(), obj->world_radius());
    }
}

void Application::focus_selection()
{
    if (const auto bounds = m_scene->selection_bounds(m_selection))
    {
        m_camera.frame(bounds->first, bounds->second);
    }
    else
    {
        m_camera.fit();
    }
}

void Application::add_uv_sphere()
{
    // Generated with mesh_proc; goes through the same pipeline as imported files.
    proc::Mesh64 sphere = proc::gen::uv_sphere(48, 24);
    m_scene->add_mesh("UV sphere", std::move(sphere));
    update_scene_bounds();
    m_camera.fit(false);
}

void Application::import_file(const std::filesystem::path& path)
{
    m_scene->import_file(path);
    m_fit_pending = true;
}

Picker& Application::active_picker()
{
    if (m_settings.pick_method == PickMethod::GpuIdBuffer)
    {
        return *m_gpu_picker;
    }
    return m_ray_picker;
}

void Application::handle_click(const ViewportClick& click)
{
    const std::vector<DrawItem> items = m_scene->draw_items(m_settings);
    PickRequest request;
    request.pixel = click.pixel;
    request.viewport = click.viewport;
    request.camera = &m_camera;
    request.items = items;
    request.shrink = 1.0f - m_settings.explode_value();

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
    if (m_settings.pick_compare)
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

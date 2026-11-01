#include "application.hpp"

#include <cfloat>

#include "core/geometry.hpp"
#include "platform/paths.hpp"
#include "render/png.hpp"
#include "ui/dock_layout.hpp"
#include "ui/properties_panel.hpp"
#include "ui/scene_panel.hpp"
#include "ui/settings_panel.hpp"
#include "ui/viewport_panel.hpp"
#include "viewer_log.hpp"

#include <imgui.h>

#include <chrono>
#include <filesystem>
#include <format>
#include <string>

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

LoggingSetup::LoggingSetup()
{
    auto& logger = logging::Logger::instance();
    ui = std::make_shared<logging::RingBufferSink>(5000);
    logger.add_sink(ui);

    file = std::make_shared<logging::FileSink>(
        logging::FileSink::timestamped_path(executable_dir() / "logs", "mesh_viewer"));
    if (file->is_open())
    {
        logger.add_sink(file);
        viewer_log.info("Log file: {}", file->path().string());
    }
    else
        viewer_log.warning("Could not open log file {}", file->path().string());
}

LoggingSetup::~LoggingSetup()
{
    auto& logger = logging::Logger::instance();
    logger.flush();
    logger.remove_sink(file);
    logger.remove_sink(ui);
}

// =============================================================================
// Application
// =============================================================================

Application::Application(const ApplicationConfig& config)
    : m_window(config.window), m_vulkan(m_window.required_vulkan_extensions())
{
    int width = 0, height = 0;
    m_window.framebuffer_size(width, height);
    m_swapchain = std::make_unique<Swapchain>(m_vulkan, m_window.create_surface(m_vulkan.instance()), width, height);
    m_swapchain->set_clear_color(window_clear_color);
    m_window.show();

    m_imgui = std::make_unique<ImGuiLayer>(m_window, m_vulkan, *m_swapchain);
    m_renderer = std::make_unique<ViewportRenderer>(m_vulkan);
    m_scene = std::make_unique<Scene>(m_vulkan);
    m_gpu_picker = std::make_unique<GpuPicker>(m_vulkan);

    m_window.set_event_handler([this](const SDL_Event& e) { handle_event(e); });

    m_batch_screenshot = config.screenshot;
    m_filter_chain = config.filters;
    m_settings.show_nodes = config.show_nodes;
    if (config.explode)
        m_settings.explode.toggle();

    for (const auto& path : config.files_to_open)
        import_file(path);
    if (config.files_to_open.empty() && config.startup_sphere)
        add_uv_sphere();
}

Application::~Application()
{
    m_vulkan.wait_idle();
}

int Application::run()
{
    while (!m_window.should_close())
        frame();
    viewer_log.info("Shutting down");
    return 0;
}

void Application::handle_event(const SDL_Event& event)
{
    if (event.type == SDL_EVENT_KEY_DOWN && event.key.key == SDLK_F12)
        m_screenshot_requested = true;
    // ESC clears the selection first and quits on a second press, unless the user
    // is typing or ESC is meant for the file dialog.
    if (event.type == SDL_EVENT_KEY_DOWN && event.key.key == SDLK_ESCAPE && !ImGui::GetIO().WantTextInput &&
        !m_file_dialog.is_open())
    {
        if (!m_selection.empty())
            m_selection.clear();
        else
            m_window.request_close();
    }
}

void Application::frame()
{
    m_window.poll_events();

    if (m_window.is_minimized())
    {
        SDL_Delay(10);
        return;
    }

    int width = 0, height = 0;
    m_window.framebuffer_size(width, height);
    m_swapchain->update(width, height);

    // Pick up finished background jobs (imports, exploded geometry).
    const std::vector<ObjectId> added = m_scene->update(m_settings);
    update_scene_bounds();
    if (!added.empty() && m_fit_pending)
    {
        m_camera.fit();
        m_fit_pending = m_scene->pending_imports() > 0;
    }
    std::erase_if(m_selection.items, [this](const SelectionItem& i) { return !m_scene->contains(i.object); });
    advance_filter_chain(added);

    // Animations (delta time of the previous frame).
    const float dt = ImGui::GetIO().DeltaTime;
    const bool camera_moving = m_camera.update(dt);
    const bool animating = m_settings.explode.update(dt) || camera_moving;

    m_imgui->begin_frame();
    draw_ui();
    ImDrawData* draw_data = m_imgui->end_frame();

    if (draw_data)
    {
        const std::vector<DrawItem> items = m_scene->draw_items(m_settings);
        const std::vector<GlyphDrawItem> glyphs = m_scene->glyph_draw_items();
        const std::vector<HighlightItem> highlight = m_scene->highlight_items(m_selection, m_settings);
        m_swapchain->render(draw_data, [&](VkCommandBuffer cb) {
            m_renderer->record(cb, m_camera, items, glyphs, highlight, m_settings);
        });
    }
    m_imgui->render_platform_windows();
    if (draw_data)
        m_swapchain->present();
    handle_screenshots(animating);
}

void Application::handle_screenshots(bool animating)
{
    if (m_screenshot_requested)
    {
        m_screenshot_requested = false;
        const auto now = std::chrono::system_clock::now();
        const auto dir = executable_dir() / "screenshots";
        std::filesystem::create_directories(dir);
        save_screenshot(
            dir / std::format("mesh_viewer_{:%Y-%m-%d_%H-%M-%S}.png", std::chrono::floor<std::chrono::seconds>(now)));
    }
    if (m_batch_screenshot.empty())
        return;
    // A few frames after everything settled: the last results are uploaded and drawn.
    const bool settled = !animating && !m_scene->busy() && !m_fit_pending && m_filter_chain.empty();
    m_settled_frames = settled ? m_settled_frames + 1 : 0;
    if (m_settled_frames < 5)
        return;
    save_screenshot(m_batch_screenshot);
    m_window.request_close();
}

void Application::advance_filter_chain(const std::vector<ObjectId>& added)
{
    if (m_filter_chain.empty())
        return;
    if (!m_chain_input && !m_chain_filter && !added.empty())
        m_chain_input = added.front(); // the first loaded mesh
    if (const FilterNode* last = m_scene->find_filter(m_chain_filter))
        m_chain_input = last->outputs.empty() ? 0 : last->outputs.front(); // 0 until it has run
    if (!m_chain_input)
        return;
    m_chain_filter = m_scene->add_filter(m_filter_chain.front(), m_chain_input);
    m_chain_input = 0;
    m_filter_chain.erase(m_filter_chain.begin());
    if (!m_chain_filter)
        m_filter_chain.clear(); // unknown type (logged): stop the chain
}

void Application::save_screenshot(const std::filesystem::path& path)
{
    const Eigen::Vector2f size = m_renderer->size();
    const std::vector<uint8_t> pixels = m_renderer->read_pixels();
    if (!pixels.empty() && write_png(path, uint32_t(size.x()), uint32_t(size.y()), pixels))
        viewer_log.info("Screenshot saved: {}", path.string());
    else
        viewer_log.error("Screenshot failed: {}", path.string());
}

void Application::draw_ui()
{
    const MenuActions actions = draw_main_menu(m_menu_state, m_settings.explode.enabled);
    if (actions.open_file)
        m_file_dialog.open();
    if (actions.add_uv_sphere)
        add_uv_sphere();
    if (actions.close_all)
    {
        m_scene->clear();
        m_selection.clear();
    }
    if (actions.exit)
        m_window.request_close();
    if (actions.toggle_explode)
        m_settings.explode.toggle();
    if (actions.fit_view)
        m_camera.fit();
    if (actions.view_preset)
        m_camera.set_view(*actions.view_preset);

    if (auto path = m_file_dialog.draw())
        import_file(*path);

    draw_dockspace();

    const ScenePanelActions scene_actions =
        draw_scene_panel(*m_scene, m_selection, m_settings.highlight.color, m_reveal_selection);
    m_reveal_selection = false;
    draw_properties_panel(*m_scene, m_selection);
    draw_settings_panel(m_settings, m_camera, *m_renderer, m_vulkan);
    m_log_panel.draw(*m_logging.ui);
    // The coloring toolbar acts on the selected object (or the only one).
    SceneObject* active = m_selection.primary() ? m_scene->find(m_selection.primary()->object) : nullptr;
    if (!active && m_scene->objects().size() == 1)
        active = m_scene->objects().front().get();
    const ViewportPanelResult viewport = draw_viewport_panel(
        *m_renderer, m_camera, m_settings, {m_scene->busy(), m_scene->jobs(), m_scene.get(), active, &m_labels});
    update_id_labels(viewport);

    if (m_menu_state.show_imgui_demo)
        ImGui::ShowDemoWindow(&m_menu_state.show_imgui_demo);

    focus_viewport_once();

    if (viewport.click)
        handle_click(*viewport.click);

    if (scene_actions.focus)
        focus_object(*scene_actions.focus);
    if (scene_actions.remove)
    {
        for (ObjectId id : m_scene->dependents(*scene_actions.remove))
            m_selection.remove_object(id);
        m_scene->remove(*scene_actions.remove);
    }
    if (scene_actions.add_filter)
    {
        const ObjectId id = m_scene->add_filter(scene_actions.add_filter->type, scene_actions.add_filter->input);
        if (id)
            m_selection.set(SelectionItem::make_object(id)); // show its parameters
    }
}

void Application::update_id_labels(const ViewportPanelResult& viewport)
{
    // Drawn next frame (one frame behind the mouse, not noticeable). Recomputed
    // only when the mouse, camera, settings or displayed data changed.
    if (!m_settings.labels.any() || !viewport.hover)
    {
        m_labels = {};
        m_label_cache = {};
        return;
    }
    const std::vector<LabelSource> sources = m_scene->label_sources(m_settings);
    IdLabelRequest request;
    request.camera = &m_camera;
    request.viewport = viewport.view_size;
    request.mouse = *viewport.hover;
    request.sources = sources;
    request.shrink = 1.0f - m_settings.explode_value();
    request.settings = &m_settings.labels;
    request.transparent = m_settings.surface_opacity < 1.0f || !m_settings.show_surface;
    const ImVec2 glyph = ImGuiLayer::label_font()->CalcTextSizeA(100.0f, FLT_MAX, 0.0f, "0000");
    request.glyph_width = glyph.x / 400.0f;
    request.glyph_height = glyph.y / 100.0f;
    if (m_label_cache.changed(request))
        m_labels = compute_id_labels(request);
}

void Application::update_scene_bounds()
{
    if (const auto bounds = m_scene->bounds())
        m_camera.set_scene_bounds(bounds->first, bounds->second);
}

void Application::focus_object(ObjectId id)
{
    if (const SceneObject* obj = m_scene->find(id); obj && obj->info.bounds.valid())
        m_camera.frame(obj->world_center(), obj->world_radius());
}

void Application::add_uv_sphere()
{
    // Generated with mesh_proc; goes through the same pipeline as imported files.
    proc::Mesh64 sphere = generate_uv_sphere(48, 24).cast<int64_t, double>();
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
        return *m_gpu_picker;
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
            return "nothing";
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
            viewer_log.info("Pick ({}): same result in {:.3f} ms", other.name(), check.milliseconds);
        else
            viewer_log.warning("Pick ({}): {} in {:.3f} ms - differs (e.g. a click exactly on an edge between faces)",
                               other.name(), describe(check.hit), check.milliseconds);
    }

    const Selection before = m_selection;
    apply_pick(m_selection, result.hit, click.modifiers);
    if (m_selection != before)
        m_reveal_selection = true;
}

} // namespace mesh_tools::viewer

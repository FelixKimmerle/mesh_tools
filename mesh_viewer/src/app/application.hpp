#pragma once

#include "benchmark.hpp"
#include "headset_mode.hpp"
#include "log/sinks.hpp"
#include "parallax_mode.hpp"
#include "stereo_mode.hpp"
#include "picking/gpu_picker.hpp"
#include "picking/ray_picker.hpp"
#include "platform/window.hpp"
#include "render/camera.hpp"
#include "render/render_settings.hpp"
#include "render/view.hpp"
#include "render/viewport_renderer.hpp"
#include "ui/app_settings.hpp"
#include "scene/scene.hpp"
#include "ui/dock_layout.hpp"
#include "ui/imgui_layer.hpp"
#include "ui/log_panel.hpp"
#include "ui/main_menu.hpp"
#include "ui/quick_launcher.hpp"
#include "ui/scene_panel.hpp"
#include "ui/viewport_panel.hpp"
#include "vulkan/context.hpp"
#include "vulkan/image_frame.hpp"
#include "vulkan/swapchain.hpp"

#include <chrono>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

struct ApplicationConfig
{
    WindowConfig window;
    std::vector<std::filesystem::path> files_to_open; // e.g. from the command line
    bool startup_sphere = false;                      // start empty (Option 1: HUD prompt in viewport)

    // Batch screenshot: once everything is loaded (and filters ran), save the 3D view
    // to this PNG and quit. Empty: interactive.
    std::filesystem::path screenshot;
    bool explode = false;    // start in the exploded view
    bool show_nodes = false; // start with nodes shown
    bool show_edges = true;  // false: start without the edges
    // Filter types to chain on the first loaded mesh: each one gets the first
    // output of the previous one (e.g. {"Gradient", "Glyphs"}).
    std::vector<std::string> filters;
    std::string color_field;         // color the first loaded mesh by this point/cell field
    std::optional<size_t> time_step; // 0-based step to jump to on the first loaded time-series mesh
    bool lock_color_range = false;   // keep color range locked when switching steps
    int harmonic_steps = 0;          // > 0: play the complex fields of the first mesh as time steps
    bool tint_back_faces = false;    // RenderSettings::tint_back_faces (already on by default)
    // Id labels to show: any of "nodes", "edges", "faces", "cells" (comma separated), and
    // where the mouse is assumed for batch screenshots (fractions of the view).
    std::string labels;
    bool labels_everywhere = false;
    bool labels_element = false;         // hover shows whole 3D element instead of only surface face
    bool labels_hover = false;           // label the selection and what is under the (--mouse) mouse
    std::vector<uint64_t> select_cells; // select these cells of block 0 of the first loaded mesh
    bool focus = false;                  // frame the selection once loaded (like the F key)
    std::optional<Eigen::Vector2f> mouse;
    std::optional<ViewPreset> view_preset; // look along an axis from the start (default: isometric)
    float zoom = 0.0f;        // mouse wheel steps applied once the view is fitted (screenshots)
    int benchmark_frames = 0; // > 0: orbit for that many frames once loaded, log the timings, quit
    bool log_file = true;     // also log into logs/ next to the executable (not for Python)
    bool reduced_ui = false;  // start with only the 3D view (a button switches to all panels)
    bool compare = false;     // one 3D view per file in files_to_open, each showing its file, cameras linked
    bool screenshot_window = false; // the batch screenshot is the whole window, not only the 3D view
    double screenshot_delay = 0.0;  // seconds the batch screenshot waits once everything is there
    // Batch screenshot / benchmark without any window (window.headless): rendered into an image
    // like Python's offscreen plots, so nothing shows up on the desktop or takes the focus. The
    // scene is render-only (Scene::set_interactive(false)): no ray tracing BVH, no exploded view
    // geometry unless the screenshot shows it.
    bool offscreen = false;
    // The parallax view, on from the start
    bool parallax = false;
    std::string camera;                       // tracking::CameraConfig::source, instead of the saved one
    std::optional<Eigen::Vector3f> fixed_eye; // instead of a camera: the eye in mm from the middle of the display
    bool fullscreen = false;
    // Stereo, on from the start; for these glasses (instead of the saved ones)
    bool stereo = false;
    std::optional<stereo::Glasses> glasses;
    // VR, on from the start; what the monitor shows then (instead of the saved setting)
    bool headset = false;
    std::optional<headset::MonitorView> monitor_view;
};

// What an Application shows when it is not the whole program (Python's Figure.show()): the
// GPU context, scene, view and selection of the caller, used and changed in place, so the
// caller keeps what the user did in the window. The context must have the window surface
// extensions (VulkanContext::available_surface_extensions()).
struct ExternalSession
{
    VulkanContext& ctx;
    std::shared_ptr<Scene> scene;
    std::vector<std::shared_ptr<View>> views; // at least one: the window's 3D views
    Selection& selection;
};

// Sets up logging for the application: terminal (default), a log file and an
// in-memory buffer for the Log panel. Lives longer than everything else.
struct LoggingSetup
{
    explicit LoggingSetup(bool log_file = true);
    ~LoggingSetup();

    std::shared_ptr<logging::FileSink> file;
    std::shared_ptr<logging::RingBufferSink> ui;
};

// Owns all subsystems and runs the main loop.
//
// Member order matters: members are destroyed in reverse order, so GPU users
// (scene, renderer) go before the ImGui layer, which goes before the
// swapchain, the Vulkan context and finally the window.
class Application
{
  public:
    explicit Application(const ApplicationConfig& config = {});
    // A window on someone else's scene (see ExternalSession).
    Application(const ApplicationConfig& config, const ExternalSession& session);
    ~Application();

    Application(const Application&) = delete;
    Application& operator=(const Application&) = delete;

    int run();

  private:
    Application(const ApplicationConfig& config, const ExternalSession* session);
    void set_up_immersive(const ApplicationConfig& config); // the parallax view, stereo and VR
    void move_out(float steps); // the scene out of the display, in the parallax view or in stereo
    std::string depth_note(const StereoView* stereo) const; // (null: not in stereo)
    std::optional<float> seen_distance() const; // of the eyes from the display, by the parallax view's camera (mm)
    void frame();
    // Draws the headset's next picture, once it wants one. False: the window can wait.
    bool headset_frame();
    // The view the headset shows: the one that was active when VR was switched on.
    size_t headset_view() const;
    void toggle_headset();
    void apply_pending_cli_actions(const std::vector<ObjectId>& added);
    void render_views(ImDrawData* draw_data, double& record_ms, double& draw_lists_ms, double& submit_ms);
    void draw_ui();
    void handle_menu_actions(const MenuActions& actions, bool linked);
    void sync_linked_cameras();
    std::vector<ParallaxMode::View> parallax_views();
    void handle_scene_actions(const ScenePanelActions& actions);
    void handle_event(const SDL_Event& event);
    // The swapchain's capture, or the offscreen image's: requested now, taken after the next frame.
    void request_capture();
    std::optional<Swapchain::Capture> take_capture();
    void update_scene_bounds();
    void load_layout();
    void save_layout() const;
    void apply_app_settings();
    // Nothing happened for a while: run() waits for the next event instead of drawing.
    bool idle() const;
    // One 3D view of the window: its View (camera, settings, visibility; shared with Python's
    // Figure), renderer and id labels, and where its panel is.
    struct ViewSlot
    {
        std::shared_ptr<View> view;
        std::unique_ptr<ViewportRenderer> renderer;
        std::unique_ptr<StereoView> stereo; // while stereo is on
        int number = 1; // "3D View <number>": the panel's stable name
        IdLabelResult labels;
        IdLabelCache label_cache;
        Eigen::Vector2f origin = Eigen::Vector2f::Zero(); // panel top left, ImGui screen coordinates
        Eigen::Vector2f size = Eigen::Vector2f::Zero();   // the 3D view in panel units
        float legend_strip = 0.0f;                        // legend strip right of it (screenshots)
        bool open = true;                                 // false: closed by the user, removed after the frame
    };
    ViewSlot& active()
    {
        return m_views[m_active];
    }
    Camera& camera()
    {
        return active().view->camera;
    }
    RenderSettings& settings()
    {
        return active().view->settings;
    }
    std::vector<View*> view_pointers(size_t first = 0) const; // all of them, m_views[first] in front
    // What the background work needs for all views (exploded geometry, topology for labels).
    RenderSettings merged_settings() const;
    void add_view(std::shared_ptr<View> view);
    std::unique_ptr<ViewportRenderer> make_renderer() const;
    void update_id_labels(ViewSlot& slot, const ViewportPanelResult& viewport);
    void focus_object(ObjectId id);
    // Frames the selection and orbits around its center; fits the whole scene without one.
    void focus_selection();
    void center_on_selection(); // Ctrl+F: the target only, same distance
    void handle_panel_key(widgets::PanelKey key); // F, Ctrl+F, Shift+F, Ctrl+A, Delete
    void select_all();                            // Ctrl+A (select_all() in selection.hpp)
    void delete_selected_objects();               // Delete: Remove for the selected objects
    void add_uv_sphere();
    void import_file(const std::filesystem::path& path, bool replace = false); // see Scene
    // Resolves a viewport click with the configured picker and updates the selection.
    void handle_click(ViewSlot& slot, const ViewportClick& click);
    // Saves the 3D view (cropped from a window capture) as PNG (F12: screenshots/ next to the executable).
    void save_screenshot(const Swapchain::Capture& capture, const std::filesystem::path& path);
    bool is_settled(bool animating) const;
    void handle_screenshots(bool animating);
    void update_benchmark(bool animating, const std::array<double, Benchmark::num_phases>& phase_ms, double frame_ms);
    // Adds the next filter of ApplicationConfig::filters once its input exists.
    void advance_filter_chain(const std::vector<ObjectId>& added);
    Picker& active_picker();

    LoggingSetup m_logging;
    Window m_window;
    std::optional<std::chrono::steady_clock::time_point> m_busy_since; // the scene busy since (Scene::busy)
    std::unique_ptr<VulkanContext> m_own_vulkan; // null with an ExternalSession
    VulkanContext& m_vulkan;
    std::unique_ptr<Swapchain> m_swapchain;    // null offscreen
    std::unique_ptr<ImageFrame> m_image_frame; // offscreen only: the "window" image
    std::unique_ptr<ImGuiLayer> m_imgui;
    bool m_offscreen_capture_requested = false;
    std::optional<Swapchain::Capture> m_offscreen_capture;
    std::shared_ptr<Scene> m_scene;
    RayPicker m_ray_picker;
    std::unique_ptr<GpuPicker> m_gpu_picker;
    std::unique_ptr<ParallaxMode> m_parallax;
    std::unique_ptr<StereoMode> m_stereo;
    float m_depth_note = 0.0f; // seconds: the view still tells where the scene stands, after move_out()
    std::unique_ptr<HeadsetMode> m_headset;
    std::weak_ptr<View> m_headset_view;

    std::vector<ViewSlot> m_views; // the 3D views (at least one)
    size_t m_active = 0;           // the one menus, settings and keys act on (focused last)
    int m_next_view_number = 1;
    std::optional<Eigen::Vector2f> m_batch_mouse; // ApplicationConfig::mouse
    std::vector<uint64_t> m_pending_select_cells;
    float m_pending_zoom = 0.0f; // ApplicationConfig::zoom, until applied
    bool m_pending_focus = false; // ApplicationConfig::focus, until applied
    Selection m_own_selection;
    Selection& m_selection; // m_own_selection, or the ExternalSession's
    bool m_reduced_ui = false; // only the 3D view (ApplicationConfig::reduced_ui; a button toggles)
    // Render on demand, anti-aliasing, progress delay, saving the layout (Settings panel).
    AppSettings m_app;
    int m_applied_msaa = 0; // the renderers' sample count (m_app.msaa_samples once applied)
    // The layout file is read and written (the standalone viewer; not Python's show(), batch
    // screenshots, benchmarks or the reduced UI).
    bool m_persist_layout = false;
    int m_events_this_frame = 0;
    std::chrono::steady_clock::time_point m_last_active = std::chrono::steady_clock::now();
    std::chrono::steady_clock::time_point m_animated_at{};
    std::chrono::steady_clock::time_point m_window_drawn_at{};
    std::vector<std::filesystem::path> m_compare_files; // --compare: the file of each view
    bool m_screenshot_window = false;                    // ApplicationConfig::screenshot_window
    double m_screenshot_delay = 0.0;                     // ApplicationConfig::screenshot_delay
    DockLayoutState m_dock;
    MeshFileDialog m_file_dialog;
    QuickLauncher m_launcher;
    LogPanel m_log_panel;
    bool m_show_log = true;
    bool m_fit_pending = false;               // re-frame once newly imported meshes arrive
    bool m_reveal_selection = false;          // selection changed in the viewport: show it in the entity browser
    std::filesystem::path m_batch_screenshot; // ApplicationConfig::screenshot
    int m_settled_frames = 0;                 // frames without background work / animation (batch screenshot)
    std::chrono::steady_clock::time_point m_settled_since;   // start of the current settled stretch
    bool m_screenshot_requested = false;                     // F12
    std::filesystem::path m_screenshot_path;                 // where the pending capture goes
    bool m_screenshot_quit = false;                          // batch screenshot captured: quit after saving
    std::vector<std::string> m_filter_chain; // filters still to add (ApplicationConfig::filters)
    ObjectId m_chain_input = 0;              // input of the next filter in the chain
    ObjectId m_chain_filter = 0;             // last filter added by the chain
    ObjectId m_first_loaded = 0;             // first loaded mesh (for --color / --step)
    std::string m_pending_color;             // ApplicationConfig::color_field
    std::optional<size_t> m_pending_step;    // ApplicationConfig::time_step
    bool m_lock_color_range = false;         // ApplicationConfig::lock_color_range
    int m_pending_harmonic = 0;              // ApplicationConfig::harmonic_steps
    std::unique_ptr<Benchmark> m_benchmark;  // ApplicationConfig::benchmark_frames (null: off / done)
    bool m_benchmark_running = false;        // loaded and settled: measuring
    int m_benchmark_settled = 0;             // settled frames before measuring
    double m_labels_ms_this_frame = 0.0;     // id labels recomputed this frame (benchmark)
};

} // namespace mesh_tools::viewer

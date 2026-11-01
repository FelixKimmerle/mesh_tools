#pragma once

#include "log/sinks.hpp"
#include "picking/gpu_picker.hpp"
#include "picking/ray_picker.hpp"
#include "platform/window.hpp"
#include "render/camera.hpp"
#include "render/render_settings.hpp"
#include "render/viewport_renderer.hpp"
#include "scene/scene.hpp"
#include "ui/imgui_layer.hpp"
#include "ui/log_panel.hpp"
#include "ui/main_menu.hpp"
#include "ui/viewport_panel.hpp"
#include "vulkan/context.hpp"
#include "vulkan/swapchain.hpp"

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

struct ApplicationConfig
{
    WindowConfig window;
    std::vector<std::filesystem::path> files_to_open; // e.g. from the command line
    bool startup_sphere = true;                       // show a UV sphere when nothing is opened

    // Batch screenshot: once everything is loaded (and filters ran), save the 3D view
    // to this PNG and quit. Empty: interactive.
    std::filesystem::path screenshot;
    bool explode = false;    // start in the exploded view
    bool show_nodes = false; // start with nodes shown
    // Filter types to chain on the first loaded mesh: each one gets the first
    // output of the previous one (e.g. {"Gradient", "Glyphs"}).
    std::vector<std::string> filters;
};

// Sets up logging for the application: terminal (default), a log file and an
// in-memory buffer for the Log panel. Lives longer than everything else.
struct LoggingSetup
{
    LoggingSetup();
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
    ~Application();

    Application(const Application&) = delete;
    Application& operator=(const Application&) = delete;

    int run();

  private:
    void frame();
    void draw_ui();
    void handle_event(const SDL_Event& event);
    void update_scene_bounds();
    void update_id_labels(const ViewportPanelResult& viewport);
    void focus_object(ObjectId id);
    void add_uv_sphere();
    void import_file(const std::filesystem::path& path);
    // Resolves a viewport click with the configured picker and updates the selection.
    void handle_click(const ViewportClick& click);
    // Saves the 3D view as PNG (F12: screenshots/ next to the executable).
    void save_screenshot(const std::filesystem::path& path);
    void handle_screenshots(bool animating);
    // Adds the next filter of ApplicationConfig::filters once its input exists.
    void advance_filter_chain(const std::vector<ObjectId>& added);
    Picker& active_picker();

    LoggingSetup m_logging;
    Window m_window;
    VulkanContext m_vulkan;
    std::unique_ptr<Swapchain> m_swapchain;
    std::unique_ptr<ImGuiLayer> m_imgui;
    std::unique_ptr<ViewportRenderer> m_renderer;
    std::unique_ptr<Scene> m_scene;
    RayPicker m_ray_picker;
    std::unique_ptr<GpuPicker> m_gpu_picker;

    Camera m_camera;
    RenderSettings m_settings;
    IdLabelResult m_labels; // id label lens, computed from the last hover
    IdLabelCache m_label_cache;
    Selection m_selection;
    MenuState m_menu_state;
    MeshFileDialog m_file_dialog;
    LogPanel m_log_panel;
    bool m_fit_pending = false;               // re-frame once newly imported meshes arrive
    bool m_reveal_selection = false;          // selection changed in the viewport: show it in the entity browser
    std::filesystem::path m_batch_screenshot; // ApplicationConfig::screenshot
    int m_settled_frames = 0;                 // frames without background work / animation (batch screenshot)
    bool m_screenshot_requested = false;      // F12
    std::vector<std::string> m_filter_chain;  // filters still to add (ApplicationConfig::filters)
    ObjectId m_chain_input = 0;               // input of the next filter in the chain
    ObjectId m_chain_filter = 0;              // last filter added by the chain
};

} // namespace mesh_tools::viewer

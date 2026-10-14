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
#include <vector>

namespace mesh_tools::viewer
{

struct ApplicationConfig
{
    WindowConfig window;
    std::vector<std::filesystem::path> files_to_open; // e.g. from the command line
    bool startup_sphere = true;                       // show a UV sphere when nothing is opened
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
    void focus_object(ObjectId id);
    void add_uv_sphere();
    void import_file(const std::filesystem::path& path);
    // Resolves a viewport click with the configured picker and updates the selection.
    void handle_click(const ViewportClick& click);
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
    Selection m_selection;
    MenuState m_menu_state;
    MeshFileDialog m_file_dialog;
    LogPanel m_log_panel;
    bool m_fit_pending = false;      // re-frame once newly imported meshes arrive
    bool m_reveal_selection = false; // selection changed in the viewport: show it in the entity browser
};

} // namespace mesh_tools::viewer

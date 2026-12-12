#pragma once

#include "render/camera.hpp"
#include "ui/dock_layout.hpp"

#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

// What the user picked in the main menu this frame.
struct MenuActions
{
    bool open_file = false;
    bool open_launcher = false;
    bool close_all = false;
    bool exit = false;
    bool fit_view = false;
    bool focus_selection = false;
    bool center_selection = false;
    bool only_view = false; // hide all panels but the 3D views (Ctrl+H)
    bool new_view = false;           // View > New view: another 3D view beside the active one
    bool toggle_camera_link = false; // View > Link cameras
    bool toggle_explode = false;
    bool toggle_log = false;         // View > Log panel (Ctrl+~)
    std::optional<ViewPreset> view_preset;
    std::optional<LayoutPreset> reset_layout; // View > Reset layout
};

// Draws the main menu bar and handles its global keyboard shortcuts (Ctrl+O, Ctrl+Space, Shift+Space, Ctrl+~).
MenuActions draw_main_menu(bool explode_enabled, bool cameras_linked, bool log_visible, LayoutPreset layout_preset);

// "File -> Open" dialog for every format mesh_io can read (Glasscockpit themed).
class MeshFileDialog
{
  public:
    MeshFileDialog();
    ~MeshFileDialog();
    void open();
    // Draws the dialog if open; returns the chosen file once confirmed.
    // The chosen files (several with Ctrl / Shift + click), empty while open or cancelled.
    std::vector<std::filesystem::path> draw();
    bool is_open() const;

  private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
    std::string m_last_directory = ".";
};

} // namespace mesh_tools::viewer

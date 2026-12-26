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
    bool toggle_parallax = false;       // View > Parallax view (P)
    bool toggle_parallax_box = false;   // View > Parallax box (Shift+P)
    bool toggle_parallax_panel = false; // View > Parallax panel
    bool toggle_fullscreen = false;     // View > Fullscreen (F11)
    std::optional<ViewPreset> view_preset;
    std::optional<LayoutPreset> reset_layout; // View > Reset layout
};

// What the menu shows as switched on.
struct MenuState
{
    bool explode = false;
    bool cameras_linked = false;
    bool log = false;
    bool parallax = false;
    bool parallax_box = false;
    bool parallax_panel = false;
    bool fullscreen = false;
    LayoutPreset layout = LayoutPreset::Compact;
};

// Draws the main menu bar and handles its global keyboard shortcuts (Ctrl+O, Ctrl+Space, Shift+Space, Ctrl+~).
MenuActions draw_main_menu(const MenuState& state);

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

#pragma once

#include "immersive/headset/headset_settings.hpp"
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
    bool toggle_parallax = false;       // 3D / VR > Parallax view (P)
    bool toggle_parallax_box = false;   // 3D / VR > Parallax box (Shift+P)
    bool toggle_parallax_panel = false; // 3D / VR > Parallax panel
    bool toggle_stereo = false;         // 3D / VR > Stereo (S)
    bool swap_eyes = false;             // Shift+S
    bool toggle_stereo_panel = false;   // 3D / VR > Stereo panel
    bool toggle_headset = false;        // 3D / VR > VR headset (V)
    bool toggle_headset_panel = false;  // 3D / VR > VR panel
    std::optional<headset::MonitorView> monitor_view; // 3D / VR > On the monitor
    bool next_monitor_view = false;                   // Shift+V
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
    bool stereo = false;
    bool stereo_panel = false;
    bool headset = false;
    bool headset_panel = false;
    headset::MonitorView monitor_view = headset::MonitorView::RightEye;
    bool fullscreen = false;
    LayoutPreset layout = LayoutPreset::Compact;
};

// Draws the main menu bar and handles its global keyboard shortcuts (Ctrl+O, Ctrl+Space, Shift+Space, Ctrl+~).
MenuActions draw_main_menu(const MenuState& state);
// The shortcuts of the 3D / VR menu (P, Shift+P, S, Shift+S, V, Shift+V): they work without the menu too, but not while typing.
void immersive_shortcuts(MenuActions& actions);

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

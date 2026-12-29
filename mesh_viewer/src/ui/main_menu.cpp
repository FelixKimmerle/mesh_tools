#include "main_menu.hpp"

#include "headset_ui.hpp"
#include "scene/mesh_loader.hpp"
#include "theme.hpp"
#include "widgets.hpp"

#include <ImGuiFileDialog.h>
#include <imgui.h>

#include <algorithm>
#include <cstring>

namespace mesh_tools::viewer
{

namespace
{
constexpr const char* dialog_key = "ChooseMeshDlgKey";
}

void immersive_shortcuts(MenuActions& actions)
{
    const auto pressed = [](ImGuiKeyChord keys) { return ImGui::Shortcut(keys, ImGuiInputFlags_RouteGlobal); };
    actions.toggle_parallax |= pressed(ImGuiKey_P);
    actions.toggle_parallax_box |= pressed(ImGuiMod_Shift | ImGuiKey_P);
    actions.toggle_stereo |= pressed(ImGuiKey_S);
    actions.swap_eyes |= pressed(ImGuiMod_Shift | ImGuiKey_S);
    actions.toggle_headset |= pressed(ImGuiKey_V);
    actions.next_monitor_view |= pressed(ImGuiMod_Shift | ImGuiKey_V);
}

MenuActions draw_main_menu(const MenuState& state)
{
    MenuActions actions;

    if (ImGui::Shortcut(ImGuiMod_Ctrl | ImGuiKey_O, ImGuiInputFlags_RouteGlobal))
    {
        actions.open_file = true;
    }
    if (ImGui::Shortcut(ImGuiMod_Ctrl | ImGuiKey_Space, ImGuiInputFlags_RouteGlobal))
    {
        actions.open_launcher = true;
    }
    if (ImGui::Shortcut(ImGuiMod_Shift | ImGuiKey_Space, ImGuiInputFlags_RouteGlobal))
    {
        actions.toggle_explode = true;
    }
    if (ImGui::Shortcut(ImGuiMod_Ctrl | ImGuiKey_GraveAccent, ImGuiInputFlags_RouteGlobal))
    {
        actions.toggle_log = true;
    }

    if (ImGui::BeginMainMenuBar())
    {
        if (ImGui::BeginMenu("File"))
        {
            if (ImGui::MenuItem("Open...", "Ctrl+O"))
            {
                actions.open_file = true;
            }
            if (ImGui::MenuItem("Quick launch...", "Ctrl+Space"))
            {
                actions.open_launcher = true;
            }
            widgets::item_tooltip("Search and create any mesh generator or apply any filter (Ctrl+Space)");
            ImGui::Separator();
            if (ImGui::MenuItem("Close all"))
            {
                actions.close_all = true;
            }
            ImGui::Separator();
            if (ImGui::MenuItem("Exit", "Alt+F4"))
            {
                actions.exit = true;
            }
            ImGui::EndMenu();
        }
        ImGui::Separator(); // vertical divider in the menu bar

        if (ImGui::BeginMenu("View"))
        {
            if (ImGui::MenuItem("Focus selection", "F"))
            {
                actions.focus_selection = true;
            }
            widgets::item_tooltip("Frame the selected meshes, blocks and cells and orbit around their center "
                                  "(nothing selected: fit everything)");
            if (ImGui::MenuItem("Center on selection", "Ctrl+F"))
            {
                actions.center_selection = true;
            }
            widgets::item_tooltip("Orbit around the center of the selection without zooming: only the camera's "
                                  "target moves (nothing selected: the center of everything)");
            if (ImGui::MenuItem("Only the view", "Ctrl+H"))
            {
                actions.only_view = true;
            }
            widgets::item_tooltip("Hide the menu and all panels but the 3D views; Ctrl+H or the button at the "
                                  "bottom right of the view brings them back");
            if (ImGui::MenuItem("Fit all", "Shift+F"))
            {
                actions.fit_view = true;
            }
            if (ImGui::BeginMenu("Camera"))
            {
                struct Item
                {
                    const char* label;
                    const char* shortcut;
                    ViewPreset preset;
                };
                static constexpr Item items[] = {
                    {"Look along +X", nullptr, ViewPreset::PosX}, {"Look along -X", nullptr, ViewPreset::NegX},
                    {"Look along +Y", nullptr, ViewPreset::PosY}, {"Look along -Y", nullptr, ViewPreset::NegY},
                    {"Look along +Z", nullptr, ViewPreset::PosZ}, {"Look along -Z", nullptr, ViewPreset::NegZ},
                    {"Isometric", "T", ViewPreset::Isometric}};
                for (const auto& item : items)
                {
                    if (ImGui::MenuItem(item.label, item.shortcut))
                    {
                        actions.view_preset = item.preset;
                    }
                }
                ImGui::Separator();
                ImGui::TextDisabled("Left drag: rotate   Middle drag: pan   Wheel: zoom   Right click: select");
                ImGui::TextDisabled("Axis gizmo (top right): click an axis to look along it");
                ImGui::EndMenu();
            }
            ImGui::Separator();
            if (ImGui::MenuItem("Exploded view", "Shift+Space", state.explode))
            {
                actions.toggle_explode = true;
            }
            if (ImGui::MenuItem("Log panel", "Ctrl+~", state.log))
            {
                actions.toggle_log = true;
            }
            ImGui::Separator();
            if (ImGui::MenuItem("Fullscreen", "F11", state.fullscreen))
            {
                actions.toggle_fullscreen = true;
            }
            ImGui::Separator();
            if (ImGui::MenuItem("New view"))
            {
                actions.new_view = true;
            }
            widgets::item_tooltip("Another 3D view of the same scene, with its own camera, settings and "
                                  "visibility (eye buttons per view in the Scene panel)");
            if (ImGui::MenuItem("Link cameras", nullptr, state.cameras_linked))
            {
                actions.toggle_camera_link = true;
            }
            widgets::item_tooltip("All views follow the camera of the view you move");
            ImGui::Separator();
            if (ImGui::MenuItem("Reset layout: Left sidebar", nullptr, state.layout == LayoutPreset::Compact))
            {
                actions.reset_layout = LayoutPreset::Compact;
            }
            widgets::item_tooltip("Scene (top-left) and Settings / Properties (bottom-left) in one left sidebar; "
                                  "3D view and Log on the right");
            if (ImGui::MenuItem("Reset layout: Balanced", nullptr, state.layout == LayoutPreset::Classic))
            {
                actions.reset_layout = LayoutPreset::Classic;
            }
            widgets::item_tooltip("Scene on the left, Settings / Properties on the right, 3D view in the center, "
                                  "Log across the bottom");
            ImGui::EndMenu();
        }
        ImGui::Separator();

        if (ImGui::BeginMenu("3D / VR"))
        {
            if (ImGui::MenuItem("Parallax view", "P", state.parallax))
            {
                actions.toggle_parallax = true;
            }
            widgets::item_tooltip("The 3D view becomes a window: the camera above the display follows your eyes, "
                                  "and you can look around the objects by moving your head");
            if (ImGui::MenuItem("Parallax box", "Shift+P", state.parallax_box, state.parallax))
            {
                actions.toggle_parallax_box = true;
            }
            widgets::item_tooltip("A grid box behind the display: shows how the parallax view is mapped");
            if (ImGui::MenuItem("Parallax panel", nullptr, state.parallax_panel))
            {
                actions.toggle_parallax_panel = true;
            }
            ImGui::Separator();
            if (ImGui::MenuItem("Stereo", "S", state.stereo))
            {
                actions.toggle_stereo = true;
            }
            widgets::item_tooltip("For glasses with colored lenses (red / cyan, green / magenta): everybody who wears "
                                  "them sees the scene in depth. Works with the parallax view and VR, too");
            if (ImGui::MenuItem("Stereo panel", nullptr, state.stereo_panel))
            {
                actions.toggle_stereo_panel = true;
            }
            ImGui::Separator();
            if (ImGui::MenuItem("VR headset", "V", state.headset))
            {
                actions.toggle_headset = true;
            }
            widgets::item_tooltip("The scene stands in your room: walk around it, look inside, and move it and its meshes "
                                  "with your hands");
            if (ImGui::BeginMenu("On the monitor", state.headset))
            {
                using headset::MonitorView;
                for (const MonitorView view : {MonitorView::RightEye, MonitorView::LeftEye, MonitorView::BothEyes,
                                               MonitorView::Scene, MonitorView::Off})
                {
                    if (ImGui::MenuItem(monitor_view_name(view), nullptr, state.monitor_view == view))
                    {
                        actions.monitor_view = view;
                    }
                }
                ImGui::Separator();
                ImGui::TextDisabled("Shift+V: the next one");
                ImGui::EndMenu();
            }
            if (ImGui::MenuItem("VR panel", nullptr, state.headset_panel))
            {
                actions.toggle_headset_panel = true;
            }
            ImGui::EndMenu();
        }
        ImGui::Separator();

        // Right-aligned Log toggle button so the minimized Log panel always has a 1-click restore target.
        // Codicons chevron_down (U+EAB4) / chevron_up (U+EAB7) from IoskeleyMonoNerdFontMono.
        constexpr const char* log_open_lbl = "Log \xee\xaa\xb4##log_toggle";   // U+EAB4 cod-chevron_down
        constexpr const char* log_closed_lbl = "Log \xee\xaa\xb7##log_toggle"; // U+EAB7 cod-chevron_up
        const char* log_lbl = state.log ? log_open_lbl : log_closed_lbl;
        const ImGuiStyle& style = ImGui::GetStyle();
        const float log_w =
            std::max(ImGui::CalcTextSize("Log \xee\xaa\xb4").x, ImGui::CalcTextSize("Log \xee\xaa\xb7").x) +
            style.FramePadding.x * 2.0f;
        const float right_x = ImGui::GetWindowWidth() - log_w - style.FramePadding.y;
        if (right_x > ImGui::GetCursorPosX() + 8.0f)
        {
            ImGui::SetCursorPosX(right_x);
        }
        if (state.log)
        {
            ImGui::PushStyleColor(ImGuiCol_Button, toggle_on_color());
        }
        if (ImGui::SmallButton(log_lbl))
        {
            actions.toggle_log = true;
        }
        if (state.log)
        {
            ImGui::PopStyleColor();
        }
        widgets::item_tooltip(state.log ? "Minimize Log panel (Ctrl+~)" : "Show Log panel (Ctrl+~)");

        ImGui::EndMainMenuBar();
    }
    return actions;
}

struct MeshFileDialog::Impl : IGFD::FileDialog
{
    Impl()
    {
        // Glasscockpit semantic colors: muted cyan for directories, muted sage-green for mesh files.
        SetFileStyle(IGFD_FileStyleByTypeDir, nullptr, ImVec4(0.46f, 0.76f, 0.86f, 1.0f));
        for (const auto& ext : readable_extensions())
        {
            const std::string dot_ext = "." + ext;
            SetFileStyle(IGFD_FileStyleByExtention, dot_ext.c_str(), ImVec4(0.52f, 0.82f, 0.58f, 1.0f));
        }
    }

  protected:
    // Single-row Nautilus/Explorer-style footer: File [input] [filter combo] [Cancel] [Open].
    bool m_DrawFooter() override
    {
        auto& fdFile = m_FileDialogInternal.fileManager;
        const float posY = ImGui::GetCursorPos().y;
        const ImGuiStyle& st = ImGui::GetStyle();

        const char* cancel_lbl = "Cancel";
        const char* ok_lbl = "Open";
        const float cancel_w = ImGui::CalcTextSize(cancel_lbl).x + st.FramePadding.x * 2.0f + 12.0f;
        const float ok_w = ImGui::CalcTextSize(ok_lbl).x + st.FramePadding.x * 2.0f + 16.0f;
        const bool can_ok = (m_FileDialogInternal.canWeContinue && std::strlen(fdFile.fileNameBuffer) > 0) ||
                            (m_FileDialogInternal.getDialogConfig().flags & ImGuiFileDialogFlags_OptionalFileName);

        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(fdFile.dLGDirectoryMode ? "Directory:" : "File:");
        ImGui::SameLine();

        float input_w = ImGui::GetContentRegionAvail().x - cancel_w - ok_w - st.ItemSpacing.x * 2.0f;
        if (!fdFile.dLGDirectoryMode)
        {
            input_w -= m_FileDialogInternal.filterManager.GetFilterComboBoxWidth() + st.ItemSpacing.x;
        }
        input_w = std::max(input_w, 80.0f);

        ImGui::PushItemWidth(input_w);
        ImGuiInputTextFlags flags = ImGuiInputTextFlags_EnterReturnsTrue;
        if (m_FileDialogInternal.getDialogConfig().flags & ImGuiFileDialogFlags_ReadOnlyFileNameField)
        {
            flags |= ImGuiInputTextFlags_ReadOnly;
        }
        if (ImGui::InputText("##FileName", fdFile.fileNameBuffer, MAX_FILE_DIALOG_NAME_BUFFER, flags))
        {
            m_FileDialogInternal.isOk = true;
        }
        if (ImGui::IsItemActive())
        {
            m_FileDialogInternal.fileInputIsActive = true;
        }
        ImGui::PopItemWidth();

        // Filter combobox (internally calls ImGui::SameLine()).
        m_FileDialogInternal.filterManager.DrawFilterComboBox(m_FileDialogInternal);

        // Cancel and Open to the right of the filter combobox on the same row.
        bool res = false;
        ImGui::SameLine();
        if (ImGui::Button("Cancel##validationdialog", ImVec2(cancel_w, 0.0f)) || m_FileDialogInternal.needToExitDialog)
        {
            m_FileDialogInternal.isOk = false;
            res = true;
        }
        ImGui::SameLine();
        ImGui::BeginDisabled(!can_ok);
        ImGui::PushStyleColor(ImGuiCol_Button, toggle_on_color());
        const bool enter_accept = can_ok && !ImGui::GetIO().WantTextInput && !fdFile.inputPathActivated &&
                                  (ImGui::IsKeyPressed(ImGuiKey_Enter, false) ||
                                   ImGui::IsKeyPressed(ImGuiKey_KeypadEnter, false));
        if (ImGui::Button("Open##validationdialog", ImVec2(ok_w, 0.0f)) || (can_ok && m_FileDialogInternal.isOk) ||
            enter_accept)
        {
            m_FileDialogInternal.isOk = true;
            res = true;
        }
        ImGui::PopStyleColor();
        ImGui::EndDisabled();

        m_FileDialogInternal.footerHeight = ImGui::GetCursorPosY() - posY;
        return res;
    }
};

MeshFileDialog::MeshFileDialog() : m_impl(std::make_unique<Impl>()) {}
MeshFileDialog::~MeshFileDialog() = default;

void MeshFileDialog::open()
{
    // e.g. "Mesh files{.vtu,.vtk},.vtu,.vtk"
    std::string list;
    for (const auto& ext : readable_extensions())
    {
        list += (list.empty() ? "." : ",.") + ext;
    }
    const std::string filters = "Mesh files{" + list + "}," + list + ",All files{.*}";

    IGFD::FileDialogConfig config;
    config.path = m_last_directory;
    config.flags = ImGuiFileDialogFlags_NoDialog; // wrapped in our own modal with top-right X close button
    config.countSelectionMax = 0;                 // any number of files (Ctrl / Shift + click)
    m_impl->OpenDialog(dialog_key, "Open mesh", filters.c_str(), config);
}

bool MeshFileDialog::is_open() const
{
    return m_impl->IsOpened(dialog_key);
}

std::vector<std::filesystem::path> MeshFileDialog::draw()
{
    std::vector<std::filesystem::path> result;
    if (!m_impl->IsOpened(dialog_key))
    {
        return result;
    }

    const ImGuiViewport* vp = ImGui::GetMainViewport();
    const ImVec2 init_size(std::min(880.0f, vp->WorkSize.x - 60.0f), std::min(600.0f, vp->WorkSize.y - 80.0f));
    ImGui::SetNextWindowPos(vp->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowSize(init_size, ImGuiCond_Appearing);
    ImGui::SetNextWindowSizeConstraints(ImVec2(560.0f, 360.0f),
                                        ImVec2(vp->WorkSize.x - 24.0f, vp->WorkSize.y - 48.0f));

    ImGui::OpenPopup("Open mesh##filedialog");
    bool popup_open = true;
    ImGui::PushStyleColor(ImGuiCol_Border, ImVec4(0.28f, 0.50f, 0.58f, 0.90f));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 1.0f);
    if (ImGui::BeginPopupModal("Open mesh##filedialog", &popup_open,
                               ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar))
    {
        const ImVec2 avail = ImGui::GetContentRegionAvail();
        if (m_impl->Display(dialog_key, ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar, avail))
        {
            if (m_impl->IsOk())
            {
                for (const auto& [name, path] : m_impl->GetSelection())
                {
                    result.emplace_back(path);
                }
                if (result.empty())
                {
                    result.emplace_back(m_impl->GetFilePathName());
                }
                m_last_directory = m_impl->GetCurrentPath();
            }
            m_impl->Close();
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }
    ImGui::PopStyleVar();
    ImGui::PopStyleColor();

    if (!popup_open)
    {
        m_impl->Close();
    }
    return result;
}

} // namespace mesh_tools::viewer

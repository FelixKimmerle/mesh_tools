#include "main_menu.hpp"

#include "scene/mesh_loader.hpp"
#include "widgets.hpp"

#include <ImGuiFileDialog.h>
#include <imgui.h>

namespace mesh_tools::viewer
{

namespace
{
constexpr const char* dialog_key = "ChooseMeshDlgKey";
}

MenuActions draw_main_menu(MenuState& state, bool explode_enabled, bool cameras_linked)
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
            if (ImGui::MenuItem("Exploded view", "Shift+Space", explode_enabled))
            {
                actions.toggle_explode = true;
            }
            ImGui::Separator();
            if (ImGui::MenuItem("New view"))
            {
                actions.new_view = true;
            }
            widgets::item_tooltip("Another 3D view of the same scene, with its own camera, settings and "
                                  "visibility (eye buttons per view in the Scene panel)");
            if (ImGui::MenuItem("Link cameras", nullptr, cameras_linked))
            {
                actions.toggle_camera_link = true;
            }
            widgets::item_tooltip("All views follow the camera of the view you move");
            ImGui::EndMenu();
        }
        ImGui::Separator();

        if (ImGui::BeginMenu("Help"))
        {
            ImGui::MenuItem("ImGui demo window", nullptr, &state.show_imgui_demo);
            ImGui::EndMenu();
        }
        ImGui::Separator();

        ImGui::EndMainMenuBar();
    }
    return actions;
}

void MeshFileDialog::open()
{
    // e.g. "Mesh files{.vtu,.vtk},.vtu,.vtk"
    std::string list;
    for (const auto& ext : readable_extensions())
    {
        list += (list.empty() ? "." : ",.") + ext;
    }
    const std::string filters = "Mesh files{" + list + "}," + list;

    IGFD::FileDialogConfig config;
    config.path = m_last_directory;
    config.flags = ImGuiFileDialogFlags_Modal;
    config.countSelectionMax = 0; // any number of files (Ctrl / Shift + click)
    ImGuiFileDialog::Instance()->OpenDialog(dialog_key, "Open mesh", filters.c_str(), config);
}

bool MeshFileDialog::is_open() const
{
    return ImGuiFileDialog::Instance()->IsOpened(dialog_key);
}

std::vector<std::filesystem::path> MeshFileDialog::draw()
{
    std::vector<std::filesystem::path> result;
    if (ImGuiFileDialog::Instance()->Display(dialog_key, ImGuiWindowFlags_NoCollapse, ImVec2(800, 600)))
    {
        if (ImGuiFileDialog::Instance()->IsOk())
        {
            // the selected files in name order (the map's), or the typed name
            for (const auto& [name, path] : ImGuiFileDialog::Instance()->GetSelection())
            {
                result.emplace_back(path);
            }
            if (result.empty())
            {
                result.emplace_back(ImGuiFileDialog::Instance()->GetFilePathName());
            }
            m_last_directory = ImGuiFileDialog::Instance()->GetCurrentPath();
        }
        ImGuiFileDialog::Instance()->Close();
    }
    return result;
}

} // namespace mesh_tools::viewer

#include "main_menu.hpp"

#include "scene/mesh_loader.hpp"

#include <ImGuiFileDialog.h>
#include <imgui.h>

namespace mesh_tools::viewer
{

namespace
{
constexpr const char* dialog_key = "ChooseMeshDlgKey";
}

MenuActions draw_main_menu(MenuState& state, bool explode_enabled)
{
    MenuActions actions;

    if (ImGui::Shortcut(ImGuiMod_Ctrl | ImGuiKey_O, ImGuiInputFlags_RouteGlobal))
        actions.open_file = true;
    if (ImGui::Shortcut(ImGuiMod_Ctrl | ImGuiKey_Space, ImGuiInputFlags_RouteGlobal))
        actions.toggle_explode = true;

    if (ImGui::BeginMainMenuBar())
    {
        if (ImGui::BeginMenu("File"))
        {
            if (ImGui::MenuItem("Open...", "Ctrl+O"))
                actions.open_file = true;
            if (ImGui::MenuItem("Add UV sphere"))
                actions.add_uv_sphere = true;
            ImGui::Separator();
            if (ImGui::MenuItem("Close all"))
                actions.close_all = true;
            ImGui::Separator();
            if (ImGui::MenuItem("Exit", "Alt+F4"))
                actions.exit = true;
            ImGui::EndMenu();
        }
        ImGui::Separator(); // vertical divider in the menu bar

        if (ImGui::BeginMenu("View"))
        {
            if (ImGui::MenuItem("Fit view", "F"))
                actions.fit_view = true;
            if (ImGui::BeginMenu("Camera"))
            {
                struct Item
                {
                    const char* label;
                    ViewPreset preset;
                };
                static constexpr Item items[] = {
                    {"Look along +X", ViewPreset::PosX}, {"Look along -X", ViewPreset::NegX},
                    {"Look along +Y", ViewPreset::PosY}, {"Look along -Y", ViewPreset::NegY},
                    {"Look along +Z", ViewPreset::PosZ}, {"Look along -Z", ViewPreset::NegZ},
                    {"Isometric", ViewPreset::Isometric}};
                for (const auto& item : items)
                    if (ImGui::MenuItem(item.label))
                        actions.view_preset = item.preset;
                ImGui::EndMenu();
            }
            ImGui::Separator();
            if (ImGui::MenuItem("Exploded view", "Ctrl+Space", explode_enabled))
                actions.toggle_explode = true;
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
        list += (list.empty() ? "." : ",.") + ext;
    const std::string filters = "Mesh files{" + list + "}," + list;

    IGFD::FileDialogConfig config;
    config.path = m_last_directory;
    config.flags = ImGuiFileDialogFlags_Modal;
    ImGuiFileDialog::Instance()->OpenDialog(dialog_key, "Open mesh", filters.c_str(), config);
}

bool MeshFileDialog::is_open() const
{
    return ImGuiFileDialog::Instance()->IsOpened(dialog_key);
}

std::optional<std::filesystem::path> MeshFileDialog::draw()
{
    std::optional<std::filesystem::path> result;
    if (ImGuiFileDialog::Instance()->Display(dialog_key, ImGuiWindowFlags_NoCollapse, ImVec2(800, 600)))
    {
        if (ImGuiFileDialog::Instance()->IsOk())
        {
            result = std::filesystem::path(ImGuiFileDialog::Instance()->GetFilePathName());
            m_last_directory = ImGuiFileDialog::Instance()->GetCurrentPath();
        }
        ImGuiFileDialog::Instance()->Close();
    }
    return result;
}

} // namespace mesh_tools::viewer

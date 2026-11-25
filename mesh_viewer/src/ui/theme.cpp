#include "theme.hpp"

#include <imgui.h>

namespace mesh_tools::viewer
{

ImVec4 action_color()
{
    return ImVec4(0.00f, 1.00f, 1.00f, 1.00f);
}

ImVec4 value_color()
{
    return ImVec4(0.00f, 1.00f, 0.00f, 1.00f);
}

ImVec4 alert_color()
{
    return ImVec4(1.00f, 1.00f, 0.00f, 1.00f);
}

ImVec4 toggle_on_color()
{
    return ImVec4(0.00f, 0.38f, 0.42f, 1.00f);
}

ImVec4 error_text_color()
{
    return ImVec4(1.00f, 0.45f, 0.40f, 1.00f);
}

ImVec4 link_text_color()
{
    return ImVec4(0.55f, 0.75f, 1.00f, 1.00f);
}

void apply_glass_cockpit_theme()
{
    ImGuiStyle& style = ImGui::GetStyle();
    ImVec4* colors = style.Colors;

    // -----------------------------------------------------------
    // SIZING & GEOMETRY (Zero Rounding, High Density)
    // -----------------------------------------------------------
    style.WindowRounding = 0.0f;
    style.ChildRounding = 0.0f;
    style.FrameRounding = 0.0f;
    style.PopupRounding = 0.0f;
    style.ScrollbarRounding = 0.0f;
    style.GrabRounding = 0.0f;
    style.TabRounding = 0.0f;

    style.WindowBorderSize = 1.0f;
    style.ChildBorderSize = 1.0f;
    style.PopupBorderSize = 1.0f;
    style.FrameBorderSize = 1.0f;
    style.TabBorderSize = 1.0f;
    style.TabBarBorderSize = 1.0f;
    style.TabBarOverlineSize = 3.0f; // accent line on top of the selected tab

    style.WindowPadding = ImVec2(6.0f, 6.0f);
    style.FramePadding = ImVec2(4.0f, 3.0f);
    style.ItemSpacing = ImVec2(4.0f, 4.0f);
    style.ItemInnerSpacing = ImVec2(4.0f, 4.0f);
    style.IndentSpacing = 12.0f;
    style.ScrollbarSize = 12.0f;
    style.GrabMinSize = 10.0f;

    // -----------------------------------------------------------
    // BASE MONOCHROME PALETTE (The UI Scaffolding)
    // -----------------------------------------------------------
    // const ImVec4 black       = ImVec4(0.00f, 0.00f, 0.00f, 1.00f);
    const ImVec4 black = ImVec4(0.03f, 0.03f, 0.03f, 1.00f);
    const ImVec4 bg_dim = ImVec4(0.05f, 0.05f, 0.05f, 1.00f);
    const ImVec4 gray_dark = ImVec4(0.12f, 0.12f, 0.12f, 1.00f);
    const ImVec4 gray_mid = ImVec4(0.25f, 0.25f, 0.25f, 1.00f);
    const ImVec4 gray_light = ImVec4(0.40f, 0.40f, 0.40f, 1.00f);

    const ImVec4 text_white = ImVec4(1.00f, 1.00f, 1.00f, 1.00f);
    const ImVec4 text_dim = ImVec4(0.50f, 0.50f, 0.50f, 1.00f);

    // -----------------------------------------------------------
    // SEMANTIC COLOR PALETTE
    // Change these underlying values when you finalize your language
    // -----------------------------------------------------------

    // Concept 1: Action & Focus (Where the user is looking/clicking)
    const ImVec4 col_action = action_color(); // Cyan
    const ImVec4 col_action_dim = ImVec4(0.00f, 0.35f, 0.35f, 1.00f);
    const ImVec4 col_action_trans = ImVec4(0.00f, 1.00f, 1.00f, 0.30f);
    const ImVec4 col_action_mid = ImVec4(0.00f, 0.50f, 0.52f, 1.00f); // pressed: still readable with white text

    // Concept 2: Value, Progress & State (Magnitudes, toggles, readouts)
    const ImVec4 col_value = value_color(); // Green
    const ImVec4 col_value_dim = ImVec4(0.00f, 0.40f, 0.00f, 1.00f);

    // Concept 3: Alerts, Targets & System Overrides (Drop targets, warnings)
    const ImVec4 col_alert = alert_color(); // Yellow

    // -----------------------------------------------------------
    // APPLYING THE SEMANTIC THEME
    // -----------------------------------------------------------

    // Text (Neutral)
    colors[ImGuiCol_Text] = text_white;
    colors[ImGuiCol_TextDisabled] = text_dim;
    colors[ImGuiCol_TextSelectedBg] = col_action_trans;

    // Backgrounds & Scaffolding (Recessed / Invisible)
    colors[ImGuiCol_WindowBg] = black;
    colors[ImGuiCol_ChildBg] = black;
    colors[ImGuiCol_PopupBg] = bg_dim;
    colors[ImGuiCol_Border] = gray_mid;
    colors[ImGuiCol_BorderShadow] = black;

    // Titles & Menus (Seamlessly blends into black panels)
    colors[ImGuiCol_TitleBg] = black;
    colors[ImGuiCol_TitleBgActive] = black;
    colors[ImGuiCol_TitleBgCollapsed] = black;
    colors[ImGuiCol_MenuBarBg] = black;

    // Tabs & Headers (Structural, using high-contrast grays so colors stand out)
    colors[ImGuiCol_Header] = gray_dark;
    colors[ImGuiCol_HeaderHovered] = gray_mid;
    colors[ImGuiCol_HeaderActive] = gray_light;
    // Selected tab: lighter background plus a cyan overline (bright when its
    // dock node is focused, dim otherwise); unselected tabs stay black.
    colors[ImGuiCol_Tab] = black;
    colors[ImGuiCol_TabHovered] = gray_mid;
    colors[ImGuiCol_TabSelected] = ImVec4(0.30f, 0.30f, 0.30f, 1.00f);
    colors[ImGuiCol_TabSelectedOverline] = col_action;
    colors[ImGuiCol_TabDimmed] = black;
    colors[ImGuiCol_TabDimmedSelected] = gray_mid;
    colors[ImGuiCol_TabDimmedSelectedOverline] = ImVec4(0.00f, 0.60f, 0.62f, 1.00f);

    // Inputs / Frames (Action conceptually)
    colors[ImGuiCol_FrameBg] = gray_dark;
    colors[ImGuiCol_FrameBgHovered] = col_action_dim;
    colors[ImGuiCol_FrameBgActive] = gray_mid; // Keep text readable

    // Buttons (Action conceptually)
    colors[ImGuiCol_Button] = gray_dark;
    colors[ImGuiCol_ButtonHovered] = col_action_dim;
    colors[ImGuiCol_ButtonActive] = col_action_mid;

    // Sliders, Toggles, Progress (Value conceptually)
    colors[ImGuiCol_CheckMark] = col_value;
    colors[ImGuiCol_SliderGrab] = col_value_dim;
    colors[ImGuiCol_SliderGrabActive] = col_value;

    // Data Visualizations (Value conceptually)
    colors[ImGuiCol_PlotLines] = col_value;
    colors[ImGuiCol_PlotLinesHovered] = col_action;
    colors[ImGuiCol_PlotHistogram] = col_value_dim;
    colors[ImGuiCol_PlotHistogramHovered] = col_value;

    // Layout & Resizing (Action conceptually)
    colors[ImGuiCol_Separator] = gray_mid;
    colors[ImGuiCol_SeparatorHovered] = col_action_dim;
    colors[ImGuiCol_SeparatorActive] = col_action;
    colors[ImGuiCol_ResizeGrip] = gray_dark;
    colors[ImGuiCol_ResizeGripHovered] = col_action_dim;
    colors[ImGuiCol_ResizeGripActive] = col_action;

    // Docking (Action & System conceptually)
    colors[ImGuiCol_DockingPreview] = col_action_trans;
    colors[ImGuiCol_DockingEmptyBg] = black;

    // Scrollbars (Structural)
    colors[ImGuiCol_ScrollbarBg] = black;
    colors[ImGuiCol_ScrollbarGrab] = gray_mid;
    colors[ImGuiCol_ScrollbarGrabHovered] = gray_light;
    colors[ImGuiCol_ScrollbarGrabActive] = col_action_dim;

    // Tables (Strictly structural, minimal ink)
    colors[ImGuiCol_TableHeaderBg] = gray_dark;
    colors[ImGuiCol_TableBorderStrong] = gray_mid;
    colors[ImGuiCol_TableBorderLight] = ImVec4(0.15f, 0.15f, 0.15f, 1.00f);
    colors[ImGuiCol_TableRowBg] = black;
    colors[ImGuiCol_TableRowBgAlt] = bg_dim;

    // Alerts & Highlights (System conceptually)
    colors[ImGuiCol_DragDropTarget] = col_alert;
    colors[ImGuiCol_NavHighlight] = col_alert;
    colors[ImGuiCol_NavWindowingHighlight] = text_white;
    colors[ImGuiCol_NavWindowingDimBg] = ImVec4(0.00f, 0.00f, 0.00f, 0.60f);
    colors[ImGuiCol_ModalWindowDimBg] = ImVec4(0.00f, 0.00f, 0.00f, 0.60f);
}

} // namespace mesh_tools::viewer

#pragma once

#include <imgui.h>

namespace mesh_tools::viewer
{

// "Glass cockpit" style: zero rounding, high density, monochrome scaffolding
// with semantic accent colors (cyan = action / focus, green = value / state,
// yellow = alerts / drop targets). Call after ImGui::CreateContext().
void apply_glass_cockpit_theme();

// Background of a toggle button that is switched on (e.g. "Explode"):
// a dark cyan that keeps white text readable.
ImVec4 toggle_on_color();

// The semantic accent colors of the theme (full intensity).
ImVec4 action_color(); // cyan: action / focus
ImVec4 value_color();  // green: value / state
ImVec4 alert_color();  // yellow: alerts / targets

// Text of errors (failed filters, ...).
ImVec4 error_text_color();
// Text of links to other items (click selects them).
ImVec4 link_text_color();

} // namespace mesh_tools::viewer

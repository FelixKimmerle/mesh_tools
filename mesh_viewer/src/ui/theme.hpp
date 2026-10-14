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

} // namespace mesh_tools::viewer

#pragma once

#include <imgui.h>

#include <cstddef>
#include <initializer_list>
#include <string>
#include <string_view>

// Small helpers so all panels lay out the same way and adapt to the available width.
namespace mesh_tools::viewer::widgets
{

// Two-column "label | value" table that stretches with the panel; long values wrap.
bool begin_property_table(const char* id);
void end_property_table();
void property_row(std::string_view label, std::string_view value);

// Text that wraps at the available width.
void wrapped_text(std::string_view text);

// Disabled-looking "(?)" with a tooltip.
void help_marker(const char* text);

// Tooltip with `text` when the previous item is hovered.
void item_tooltip(std::string_view text);

// Glasscockpit checkbox: symmetric inset square instead of ImGui's asymmetric checkmark.
bool checkbox(const char* label, bool* v);

// Rows of checkboxes / buttons that wrap: call before the next one instead of ImGui::SameLine();
// it stays on this line only if it fits into the window (else it starts the next line).
void same_line_if_fits(float next_width);
float checkbox_width(const char* label);
float button_width(const char* label, bool small = false);

// The item width that leaves room right of the widgets for the longest of these labels (use with
// ImGui::PushItemWidth): panels with "widget  label" rows never cut a label off.
float item_width_for_labels(std::initializer_list<const char*> labels);

// The shortcuts about the selection, for the panels that show it (3D views, Scene, Properties;
// not Settings or Log): F frames it, Ctrl+F orbits around it without zooming, Shift+F fits all,
// Ctrl+A selects all on its level, Delete removes the selected meshes. Only while `active` (the
// window has the keyboard focus, or a 3D view is hovered) and no text is being typed.
enum class PanelKey
{
    None,
    Focus,
    Center,
    FitAll,
    SelectAll,
    Delete,
};
PanelKey panel_key(bool active);

// Progress bar of a background job: "<name>: <stage>" on the bar; a negative
// fraction (unknown progress) shows an animated bar.
void job_progress_bar(std::string_view name, std::string_view stage, float fraction, float width);

// "40000" -> "40 000" (thin grouping, readable in any locale).
std::string format_count(size_t value);

} // namespace mesh_tools::viewer::widgets

#pragma once

#include <imgui.h>

#include <cstddef>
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

// "40000" -> "40 000" (thin grouping, readable in any locale).
std::string format_count(size_t value);

} // namespace mesh_tools::viewer::widgets

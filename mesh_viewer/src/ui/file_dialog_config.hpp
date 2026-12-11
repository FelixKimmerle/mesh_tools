#pragma once

// Glasscockpit customization for ImGuiFileDialog (included via CUSTOM_IMGUIFILEDIALOG_CONFIG).

// Tight path breadcrumbs and quick sibling-folder dropdown on '/'.
#define CUSTOM_PATH_SPACING 2
#define USE_QUICK_PATH_SELECT

// Keyboard navigation (Up/Down/Enter/Backspace) and Escape to close.
#define USE_EXPLORATION_BY_KEYS
#define IGFD_KEY_UP ImGuiKey_UpArrow
#define IGFD_KEY_DOWN ImGuiKey_DownArrow
#define IGFD_KEY_ENTER ImGuiKey_Enter
#define IGFD_KEY_BACKSPACE ImGuiKey_Backspace
#define USE_DIALOG_EXIT_WITH_KEY
#define IGFD_EXIT_KEY ImGuiKey_Escape

// Clean technical labels, ISO dates, and standard byte units.
#define dirEntryString "[DIR] "
#define linkEntryString "[LNK] "
#define fileEntryString ""
#define fileNameString "File:"
#define dirNameString "Directory:"
#define okButtonString "Open"
#define cancelButtonString "Cancel"
#define DateTimeFormat "%Y-%m-%d %H:%M"
#define fileSizeBytes "B"
#define fileSizeKiloBytes "KB"
#define fileSizeMegaBytes "MB"
#define fileSizeGigaBytes "GB"

// Subtle ASCII sort indicators and right-aligned fallback buttons.
#define USE_CUSTOM_SORTING_ICON
#define tableHeaderAscendingIcon "^ "
#define tableHeaderDescendingIcon "v "
#define okCancelButtonAlignement 1.0f
#define invertOkAndCancelButtons 1

#pragma once

#include <SDL3/SDL.h>

#include <Eigen/Dense>

#include <optional>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

// A connected display.
struct DisplayInfo
{
    SDL_DisplayID id = 0;
    std::string name;                       // e.g. "AG276QZD2"; made unique among the connected ones
    SDL_Rect bounds{};                      // on the desktop, in window coordinates
    std::optional<Eigen::Vector2f> size_mm; // of its image, as reported by the display (EDID)
};

// All displays, the primary one first.
std::vector<DisplayInfo> list_displays();

// The size of the image in the EDID data of a display (its detailed timing, else the size in full
// centimeters) and its name.
struct EdidInfo
{
    std::string name;
    Eigen::Vector2f size_mm = Eigen::Vector2f::Zero();
    Eigen::Vector2i resolution = Eigen::Vector2i::Zero(); // of the preferred mode
};
std::optional<EdidInfo> parse_edid(const std::vector<unsigned char>& data);

// Where a window is on its display (window coordinates from the display's top left corner). Wayland
// does not tell: exact if the window is fullscreen, else a good guess.
struct WindowPlacement
{
    Eigen::Vector2f origin = Eigen::Vector2f::Zero();
    bool exact = true;
};
WindowPlacement window_placement(SDL_Window* window, const DisplayInfo& display);

} // namespace mesh_tools::viewer

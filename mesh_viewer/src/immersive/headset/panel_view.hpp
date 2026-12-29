#pragma once

#include "placement.hpp"

#include <Eigen/Dense>

#include <array>
#include <optional>

namespace mesh_tools::viewer::headset
{

// The part of both eyes' pictures in which a flat panel is. The menu gets pictures of its own there, with all pixels,
// however few the scene has at the moment: text is what one sees it at first.
struct PanelView
{
    std::array<EyeView, 2> eyes;           // the same, but only that part
    std::array<Eigen::Vector2i, 2> pixels; // of it
    // The edges of the panel in each of them, see EyePicture::Outline.
    std::array<std::array<Eigen::Vector3f, 4>, 2> outlines;
};

// `corners`: of the panel, in the room, one after the other; `pixels`: that the whole pictures would have.
// None if one of the eyes does not see it.
std::optional<PanelView> panel_view(const std::array<Eigen::Vector3d, 4>& corners, const std::array<EyeView, 2>& eyes,
                                    const Eigen::Vector2i& pixels);

} // namespace mesh_tools::viewer::headset

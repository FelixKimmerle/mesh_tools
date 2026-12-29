#pragma once

#include "placement.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <array>
#include <optional>

namespace mesh_tools::viewer::headset
{

// A flat panel as pictures that hang in the room where it is, one for each eye: what the eye sees through the panel's
// rectangle as if that were a window. So the menu has all its pixels, however few the scene has at the moment (text is
// what one sees it at first), and what is in front of it, like a hand, is in the right place, too.
struct PanelView
{
    Eigen::Isometry3d pose; // of the pictures' middle, in the room; x right, y up, z towards the viewer
    Eigen::Vector2d size;   // of the pictures (m): the panel and a transparent border, which makes its edges smooth
    Eigen::Vector2i pixels; // the same for both eyes
    float pixel_scale;      // how many of them there are for one of the headset's
    std::array<EyeView, 2> eyes; // at the eyes, but facing the panel, whichever way they look
    std::array<Eigen::Vector3f, 4> outline; // the edges of the panel, see EyePicture::Outline
};

// `pose`, `size`: of the panel, in the room; `pixels`: that the headset recommends for the whole view, also the most
// that the panel gets; `before`: PanelView::pixels of the last time, kept as long as they fit, so texts stay calm.
// None if neither eye sees it, or if one is behind it or nearly in its plane.
std::optional<PanelView> panel_view(const Eigen::Isometry3d& pose, const Eigen::Vector2d& size,
                                    const std::array<EyeView, 2>& eyes, const Eigen::Vector2i& pixels,
                                    const Eigen::Vector2i& before = Eigen::Vector2i::Zero());

} // namespace mesh_tools::viewer::headset

#pragma once

#include "picking/visible_depths.hpp"
#include "render/anaglyph.hpp"
#include "render/camera.hpp"

#include <Eigen/Dense>

#include <array>
#include <optional>

// Where the two eyes are in a scene that a display shows in stereo. The view that is there already (the camera's, that
// of somebody with a headset, a window of the parallax view) is that of the point between the eyes; they look past it
// in parallel, and their pictures are shifted so that they agree at one depth: that is where the screen is. What is
// nearer is in front of it. (Eyes that turn towards each other would see the picture's corners at different heights.)
namespace mesh_tools::viewer::stereo
{

struct DepthSettings
{
    float eye_distance = 63.0f; // mm, of those who watch
    // A computer's picture fills a small part of the view, but shows a scene as if one stood right before it: with the
    // real distance between the eyes, near and far things would be so far apart on the screen that nobody can see them
    // as one. So the eyes get closer together, until nothing is further apart than `most_depth`.
    bool limited = true;
    float most_depth = 0.025f; // from the nearest to the farthest thing, as a share of the picture's width
    float in_front = 0.3f;     // how much of that is in front of the screen, 0..1, when the scene is framed
    // Zooming moves the scene towards those who watch, and out through the screen. False: `in_front` always holds.
    bool comes_closer = true;

    bool operator==(const DepthSettings&) const = default;
};

// Lengths of the scene.
struct EyePair
{
    float distance = 0.0f; // between the eyes
    float screen = 1.0f;   // depth of the screen

    // How far to the right the right eye's picture shows something at this depth, compared to the left eye's, as a
    // share of the picture's width. < 0: it is in front of the screen.
    float parallax(float depth, const Frustum& middle) const;
};

// The depth of the screen that puts `in_front` of the visible depth in front of it. `closer`: the scene has come this
// much closer since then, and the screen is still at the same distance; but something always reaches it.
float choose_screen(const DepthRange& visible, float in_front, float closer = 0.0f);
// `picture_height`: on the display, mm. `screen`: where it has to be, if that is not up to the settings.
EyePair choose_eyes(const Frustum& middle, float picture_height, const DepthRange& visible,
                    const DepthSettings& settings, const std::optional<float>& screen = {});

// How near and far the visible things are, for the eyes. When a part comes into view or leaves it, this changes in a
// short glide, so that those who watch can follow the depth. The view's own way through the scene counts at once: when
// it zooms, the screen stays where it is in the scene, and the two pictures do not slide against each other.
class SteadyDepths
{
  public:
    // Once per picture. True: it has arrived at `visible`.
    bool update(const Frustum& view, const DepthRange& visible, float dt);
    const DepthRange& range() const
    {
        return m_range;
    }

  private:
    bool m_known = false;
    DepthRange m_range;
    Eigen::Vector3d m_eye = Eigen::Vector3d::Zero(); // of the last picture
    Eigen::Vector3f m_forward = -Eigen::Vector3f::UnitZ();
};

// What an eye sees. `side`: -1 left, 1 right. `across`: from the left eye to the right one, a unit vector in the axes
// of the view (not straight to the right if somebody tilts their head).
Frustum eye_of(const Frustum& middle, const EyePair& pair, float side,
               const Eigen::Vector3f& across = Eigen::Vector3f::UnitX());

// Two pictures that were made for something else, for the eyes of a headset, as one picture on a display.
struct CommonPicture
{
    // What it shows: what both of them show, less at the top and the bottom if `aspect` is wide (or at the sides if it
    // is narrow), and black beside it if that is not enough.
    Frustum middle;
    std::array<PicturePlace, 2> places; // of it in the two
};
CommonPicture common_picture(const std::array<Frustum, 2>& eyes, float screen, float aspect);

// How far behind the display (mm; < 0: before it) somebody sees something, whose pictures for the two eyes are `apart`
// on it (mm, as EyePair::parallax()). None: too far apart, no eyes could look at it.
std::optional<float> seen_behind(float apart, float eye_distance, float viewer_distance);
// The angle that a picture of this height fills for somebody at this distance (both in mm), radians.
float seen_angle(float height, float viewer_distance);

} // namespace mesh_tools::viewer::stereo

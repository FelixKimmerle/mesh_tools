#pragma once

#include <Eigen/Dense>

#include <array>

// Two pictures in one for glasses with colored lenses (anaglyphs): what the display's red, green and blue pixels have
// to show so that each eye sees its own picture, as well as such glasses can do it.
namespace mesh_tools::viewer::stereo
{

enum class Glasses
{
    RedCyan,      // red for the left eye
    GreenMagenta, // green for the left eye
    Own,          // any other colors (StereoSettings::own_lenses)
};
inline constexpr size_t kinds_of_glasses = 3;

// The shares of the display's red, green and blue light that get through to the eyes.
struct Lenses
{
    Eigen::Vector3f left = {1.0f, 1.0f, 0.0f}; // (yellow and blue)
    Eigen::Vector3f right = {0.0f, 0.0f, 1.0f};

    bool operator==(const Lenses&) const = default;
};
Lenses lenses_of(Glasses glasses, const Lenses& own);

// What becomes of the colors. An eye sees only what its lens lets through, so there are no right colors.
enum class ColorMethod
{
    Best,      // as close to the real colors as possible, in brightness first of all (least squares, E. Dubois)
    Plain,     // red from the left picture, green and blue from the right one: strong colors, which flicker if one
               // eye sees something bright and the other one something dark
    HalfColor, // the left eye sees shades of gray instead of red
    Gray,      // no colors, the calmest
};

// How a display and glasses get along. No lens is perfect: the picture for the other eye shines through a bit, a
// "ghost". It is taken away from what this eye gets.
struct LensCalibration
{
    // How bright the other eye's picture is, relative to one's own, through this lens.
    float left_leak = 0.0f;
    float right_leak = 0.0f;
    // Nothing can be taken away from black: ghosts in dark places need a black that is less dark. 0: black stays
    // black, 1: as bright as it takes.
    float lift_black = 0.0f;
    float balance = 0.0f; // -1..1: < 0 makes the left picture darker, > 0 the right one

    bool operator==(const LensCalibration&) const = default;
};
// Where to start: what the measured matrices of E. Dubois take away.
LensCalibration usual_calibration(Glasses glasses);

// light of the display = left * (light of the left picture) + right * (light of the right one) + always, limited to
// 0..1. Light is linear: the values of the pictures go through the curve of an sRGB display to the power of `curve`.
struct Mix
{
    Eigen::Matrix3f left = Eigen::Matrix3f::Zero();
    Eigen::Matrix3f right = Eigen::Matrix3f::Zero();
    Eigen::Vector3f always = Eigen::Vector3f::Zero();
    float curve = 1.0f;

    // Exactly what the shader does (anaglyph.glsl); values of the display, 0..1.
    Eigen::Vector3f operator()(const Eigen::Vector3f& left_values, const Eigen::Vector3f& right_values) const;
    Eigen::Vector3f to_light(const Eigen::Vector3f& values) const;
    Eigen::Vector3f to_values(const Eigen::Vector3f& light) const;
};

struct MixWishes
{
    Glasses glasses = Glasses::RedCyan;
    Lenses own_lenses;
    bool swap_eyes = false; // the lenses are the other way round
    ColorMethod method = ColorMethod::Best;
    float saturation = 1.0f; // of both pictures before they are mixed; 0: gray
    LensCalibration calibration;
    float gamma = 2.2f; // of the display
};
Mix make_mix(const MixWishes& wishes);

// Where a picture is in another one: its point p (-1..1, y down) is scale * p + offset there.
struct PicturePlace
{
    Eigen::Vector2f scale = Eigen::Vector2f::Ones();
    Eigen::Vector2f offset = Eigen::Vector2f::Zero();
};

} // namespace mesh_tools::viewer::stereo

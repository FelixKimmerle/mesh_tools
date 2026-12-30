#include "anaglyph.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace mesh_tools::viewer::stereo
{

using Eigen::Matrix3f;
using Eigen::Vector3f;

namespace
{

const Vector3f brightness{0.2126f, 0.7152f, 0.0722f}; // of the display's red, green and blue light

// What the red, green and blue pixels take from the two pictures, and how much of the other colors an eye sees with
// them: row c, column j: the light of color j that disturbs who should see only color c.
struct Model
{
    Matrix3f left, right;
    Matrix3f through_left, through_right; // for a leak of 1
};

Matrix3f rows(const Vector3f& r, const Vector3f& g, const Vector3f& b)
{
    Matrix3f m;
    m << r.transpose(), g.transpose(), b.transpose();
    return m;
}

// The matrices that E. Dubois computed from the measured light of a display and lenses, for the glasses that most
// people have: "Conversion of a Stereo Pair to Anaglyph with the Least-Squares Projection Method" (red / cyan) and
// "A projection method to generate anaglyph stereo images" (green / magenta, as published since). They are taken apart
// into the picture for each eye (every row for white adds up to 1) and the ghosts they remove; with the leaks of
// usual_calibration(), make_mix() puts them together again (tested).
Model measured(Glasses glasses)
{
    const Vector3f none = Vector3f::Zero();
    if (glasses == Glasses::GreenMagenta)
    {
        return {rows(none, {0.2594f, 0.6100f, 0.1306f}, none),
                rows({0.4205f, 0.5604f, 0.0191f}, none, {0.0088f, 0.0735f, 0.9177f}),
                rows(none, {0.2585f, 0.0f, 0.7415f}, none), rows({0.0f, 1.2746f, 0.0f}, none, {0.0f, 0.1911f, 0.0f})};
    }
    return {rows({0.4162f, 0.4276f, 0.1562f}, none, none),
            rows(none, {0.3287f, 0.6635f, 0.0078f}, {-0.0233f, -0.0834f, 1.1067f}),
            rows({0.0f, 0.8864f, 0.1136f}, none, none), rows(none, {1.0201f, 0.0f, 0.0f}, {0.8008f, 0.0f, 0.0f})};
}

// Which share of each color is for the left eye.
Vector3f left_share(const Lenses& lenses)
{
    Vector3f share;
    for (int c = 0; c < 3; ++c)
    {
        const float sum = lenses.left[c] + lenses.right[c];
        share[c] = sum > 0.0f ? lenses.left[c] / sum : 0.5f;
    }
    return share;
}

// The same idea for any lenses, without having measured them: the display's light through each lens should look like
// the picture for that eye, in the CIE's XYZ, where distances are about brightness first.
std::pair<Matrix3f, Matrix3f> closest(const Lenses& lenses)
{
    Matrix3f xyz; // of sRGB light
    xyz << 0.4124f, 0.3576f, 0.1805f, 0.2126f, 0.7152f, 0.0722f, 0.0193f, 0.1192f, 0.9505f;
    const Matrix3f l = xyz * lenses.left.asDiagonal(), r = xyz * lenses.right.asDiagonal();
    const Matrix3f a = l.transpose() * l + r.transpose() * r + 1e-4f * Matrix3f::Identity();
    const Matrix3f solved = a.inverse();
    Matrix3f left = solved * l.transpose() * xyz, right = solved * r.transpose() * xyz;
    for (int c = 0; c < 3; ++c) // white stays white
    {
        const float sum = left.row(c).sum() + right.row(c).sum();
        const float scale = sum > 1e-3f ? 1.0f / sum : 0.0f;
        left.row(c) *= scale;
        right.row(c) *= scale;
    }
    return {left, right};
}

// All colors of one eye disturb all of the other one, as bright as they are.
Matrix3f even_leak(const Vector3f& own, const Vector3f& others)
{
    const Vector3f light = others.cwiseProduct(brightness);
    const float all = std::max(light.sum(), 1e-6f);
    return own * light.transpose() / all;
}

Model make_model(const MixWishes& w)
{
    const Lenses lenses = lenses_of(w.glasses, w.own_lenses);
    const Vector3f left = left_share(lenses), right = Vector3f::Ones() - left;
    Model m;
    if (w.glasses == Glasses::Own)
    {
        m.through_left = even_leak(left, right);
        m.through_right = even_leak(right, left);
        std::tie(m.left, m.right) = closest(lenses);
    }
    else
    {
        m = measured(w.glasses);
    }
    switch (w.method)
    {
    case ColorMethod::Best:
        break;
    case ColorMethod::Plain:
        m.left = left.asDiagonal();
        m.right = right.asDiagonal();
        break;
    case ColorMethod::HalfColor:
        m.left = left * brightness.transpose();
        m.right = right.asDiagonal();
        break;
    case ColorMethod::Gray:
        m.left = left * brightness.transpose();
        m.right = right * brightness.transpose();
        break;
    }
    return m;
}

} // namespace

Lenses lenses_of(Glasses glasses, const Lenses& own)
{
    switch (glasses)
    {
    case Glasses::RedCyan:
        return {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 1.0f}};
    case Glasses::GreenMagenta:
        return {{0.0f, 1.0f, 0.0f}, {1.0f, 0.0f, 1.0f}};
    case Glasses::Own:
        break;
    }
    return own;
}

LensCalibration usual_calibration(Glasses glasses)
{
    switch (glasses)
    {
    case Glasses::RedCyan:
        return {.left_leak = 0.0519f, .right_leak = 0.1445f};
    case Glasses::GreenMagenta:
        return {.left_leak = 0.0945f, .right_leak = 0.2020f};
    case Glasses::Own:
        break;
    }
    return {};
}

Mix make_mix(const MixWishes& w)
{
    const Model model = make_model(w);
    const LensCalibration& c = w.calibration;

    // What an eye sees with its colors: light + leaks * light. That should be the picture, so the display gets
    // (1 + leaks)^-1 * picture. The picture first has to fit: the darkest that can be seen is what leaks through
    // where the other picture is white. Raising black that far keeps everything between 0 and 1; otherwise only white
    // stays what it is, and what is too dark or too bright is cut off.
    const Matrix3f leaks = c.left_leak * model.through_left + c.right_leak * model.through_right;
    const Vector3f most = leaks.rowwise().sum();
    const float lift = std::clamp(c.lift_black, 0.0f, 1.0f);
    const Vector3f black = lift * most, white = Vector3f::Ones() + (1.0f - lift) * most;
    const Matrix3f apart = (Matrix3f::Identity() + leaks).inverse();
    const Matrix3f fit = apart * (white - black).asDiagonal();

    const Matrix3f colors =
        w.saturation * Matrix3f::Identity() + (1.0f - w.saturation) * Vector3f::Ones() * brightness.transpose();
    Mix mix;
    mix.left = fit * model.left * colors * (1.0f - std::clamp(-c.balance, 0.0f, 1.0f));
    mix.right = fit * model.right * colors * (1.0f - std::clamp(c.balance, 0.0f, 1.0f));
    mix.always = apart * black;
    mix.curve = w.gamma / 2.2f;
    if (w.swap_eyes)
    {
        std::swap(mix.left, mix.right);
    }
    return mix;
}

Vector3f Mix::to_light(const Vector3f& values) const
{
    return values.unaryExpr([this](float v) {
        const float srgb = v <= 0.04045f ? v / 12.92f : std::pow((v + 0.055f) / 1.055f, 2.4f);
        return std::pow(srgb, curve);
    });
}

Vector3f Mix::to_values(const Vector3f& light) const
{
    return light.unaryExpr([this](float l) {
        const float srgb = std::pow(std::clamp(l, 0.0f, 1.0f), 1.0f / curve);
        return srgb <= 0.0031308f ? 12.92f * srgb : 1.055f * std::pow(srgb, 1.0f / 2.4f) - 0.055f;
    });
}

Vector3f Mix::operator()(const Vector3f& left_values, const Vector3f& right_values) const
{
    return to_values(left * to_light(left_values) + right * to_light(right_values) + always);
}

} // namespace mesh_tools::viewer::stereo

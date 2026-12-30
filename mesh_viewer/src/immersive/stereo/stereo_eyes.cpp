#include "stereo_eyes.hpp"

#include <algorithm>
#include <cmath>

namespace mesh_tools::viewer::stereo
{

using Eigen::Vector2f;
using Eigen::Vector3f;

float EyePair::parallax(float depth, const Frustum& middle) const
{
    return distance * (1.0f / screen - 1.0f / depth) / (2.0f * middle.half.x());
}

float choose_screen(const DepthRange& visible, float in_front, float closer)
{
    const float near = std::max(visible.near + closer, 0.05f * visible.near); // where it was
    const float far = std::max(visible.far + closer, near);
    // Halfway between two depths on the screen is halfway between 1 / depth.
    const float screen = 1.0f / std::lerp(1.0f / near, 1.0f / far, std::clamp(in_front, 0.0f, 1.0f));
    return std::clamp(screen, visible.near, std::max(visible.near, visible.far));
}

EyePair choose_eyes(const Frustum& middle, float picture_height, const DepthRange& visible,
                    const DepthSettings& settings, const std::optional<float>& screen)
{
    EyePair pair;
    pair.screen = std::max(screen.value_or(choose_screen(visible, settings.in_front)), 1e-6f * middle.z_far);
    // As large as the scene is on the screen, the eyes are apart in it.
    const float height = 2.0f * middle.half.y() * pair.screen;
    pair.distance = settings.eye_distance * height / std::max(picture_height, 1.0f);
    if (settings.limited)
    {
        const float near = std::min(visible.near, pair.screen), far = std::max(visible.far, pair.screen);
        const float most = settings.most_depth * 2.0f * middle.half.x();
        pair.distance = std::min(pair.distance, most / std::max(1.0f / near - 1.0f / far, 1e-12f / far));
    }
    return pair;
}

bool SteadyDepths::update(const Frustum& view, const DepthRange& visible, float dt)
{
    constexpr float seconds = 0.15f, another_scene = 3.0f, close = 0.002f;
    const Vector3f forward = view.forward();
    // Where something in the middle of the last picture is now.
    const auto carried = [&](float depth) {
        return float((m_eye + (depth * m_forward).cast<double>() - view.eye).dot(forward.cast<double>()));
    };
    const float near = carried(m_range.near), far = carried(m_range.far);
    m_eye = view.eye;
    m_forward = forward;
    const auto elsewhere = [](float was, float is) { return was * another_scene < is || was > is * another_scene; };
    if (!m_known || (elsewhere(near, visible.near) && elsewhere(far, visible.far)))
    {
        m_known = true;
        m_range = visible;
        return true;
    }
    // (what was near may be behind the eyes now)
    m_range.near = std::max(near, 0.05f * visible.near);
    m_range.far = std::max({far, 0.05f * visible.far, m_range.near});
    const float to_near = std::log(visible.near / m_range.near), to_far = std::log(visible.far / m_range.far);
    if (std::max(std::abs(to_near), std::abs(to_far)) < close)
    {
        m_range = visible;
        return true;
    }
    const float t = 1.0f - std::exp(-std::max(dt, 0.0f) / seconds);
    m_range.near *= std::exp(t * to_near);
    m_range.far *= std::exp(t * to_far);
    return false;
}

Frustum eye_of(const Frustum& middle, const EyePair& pair, float side, const Vector3f& across)
{
    const Vector3f offset = 0.5f * side * pair.distance * across;
    const float depth = std::max(pair.screen + offset.z(), 0.05f * pair.screen); // of the screen, from there
    Frustum eye = middle;
    eye.eye += (middle.orientation * offset).cast<double>();
    eye.center = (middle.center * pair.screen - offset.head<2>()) / depth;
    eye.half = middle.half * pair.screen / depth;
    return eye;
}

CommonPicture common_picture(const std::array<Frustum, 2>& eyes, float screen, float aspect)
{
    CommonPicture out;
    Frustum& middle = out.middle;
    middle = eyes[0];
    middle.eye = 0.5 * (eyes[0].eye + eyes[1].eye);
    middle.orientation = eyes[0].orientation.slerp(0.5f, eyes[1].orientation).normalized();

    // A point of the screen (at depth 1 from the middle, x right, y up) in the picture of an eye.
    const auto see = [&](const Frustum& eye, const Vector2f& at) {
        const Vector3f p = middle.orientation * Vector3f(at.x() * screen, at.y() * screen, -screen);
        const Vector3f q = eye.orientation.conjugate() * Vector3f(p + (middle.eye - eye.eye).cast<float>());
        const Vector2f there = (q.head<2>() / -q.z() - eye.center).cwiseQuotient(eye.half);
        return Vector2f(there.x(), -there.y());
    };
    // Exact for eyes that look in the same direction, and close if the displays are turned outwards a bit.
    struct Line
    {
        Vector2f slope, at_zero;
    };
    std::array<Line, 2> lines;
    Vector2f low = Vector2f::Constant(-1e9f), high = Vector2f::Constant(1e9f); // that both see
    for (size_t i = 0; i < 2; ++i)
    {
        const float step = 0.5f;
        const Vector2f x = see(eyes[i], {step, 0.0f}) - see(eyes[i], {-step, 0.0f});
        const Vector2f y = see(eyes[i], {0.0f, step}) - see(eyes[i], {0.0f, -step});
        lines[i] = {Vector2f(x.x(), y.y()) / (2.0f * step), see(eyes[i], Vector2f::Zero())};
        const Vector2f a = (-Vector2f::Ones() - lines[i].at_zero).cwiseQuotient(lines[i].slope);
        const Vector2f b = (Vector2f::Ones() - lines[i].at_zero).cwiseQuotient(lines[i].slope);
        low = low.cwiseMax(a.cwiseMin(b));
        high = high.cwiseMin(a.cwiseMax(b));
    }
    middle.center = 0.5f * (low + high);
    const Vector2f all = (0.5f * (high - low)).cwiseMax(1e-3f);
    // The pictures for a headset are about square: all of them would only fill the middle of a window.
    constexpr float least = 0.65f; // of the height or the width that is shown
    const float height = std::max(std::min(all.y(), all.x() / aspect), least * all.y());
    const float width = std::max(std::min(all.x(), all.y() * aspect), least * all.x());
    middle.half.y() = std::max(height, width / aspect);
    middle.half.x() = aspect * middle.half.y();
    for (size_t i = 0; i < 2; ++i)
    {
        const auto& [slope, at_zero] = lines[i];
        out.places[i].scale = slope.cwiseProduct(Vector2f(middle.half.x(), -middle.half.y()));
        out.places[i].offset = slope.cwiseProduct(middle.center) + at_zero;
    }
    return out;
}

std::optional<float> seen_behind(float apart, float eye_distance, float viewer_distance)
{
    if (apart > 0.95f * eye_distance)
    {
        return std::nullopt;
    }
    return viewer_distance * apart / (eye_distance - apart);
}

float seen_angle(float height, float viewer_distance)
{
    return 2.0f * std::atan(0.5f * height / viewer_distance);
}

} // namespace mesh_tools::viewer::stereo

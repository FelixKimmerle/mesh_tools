#include "stereo_eyes.hpp"

#include <algorithm>
#include <cmath>

namespace mesh_tools::viewer::stereo
{

using Eigen::Vector2f;
using Eigen::Vector3f;

float EyePair::parallax(float depth, const Frustum& middle) const
{
    return distance * (convergence - 1.0f / depth) / (2.0f * middle.half.x());
}

float choose_convergence(const Frustum& middle, float picture_width, float eye_distance, const DepthRange& visible,
                         const DepthSettings& settings)
{
    constexpr float usual = DepthSettings::usual;
    constexpr float widest = 50.0f; // mm: further apart, people would have to turn their eyes outwards
    // Halfway between two depths on the screen is halfway between 1 / depth.
    const float per_depth = eye_distance / (2.0f * middle.half.x());
    if (!(per_depth > 0.0f))
    {
        return std::lerp(1.0f / visible.near, 1.0f / visible.far, usual);
    }
    const float depth = per_depth * (1.0f / visible.near - 1.0f / visible.far);
    const float in_front = usual * depth + (settings.in_front - usual) * settings.most_depth;
    return 1.0f / visible.near - std::max(in_front, depth - widest / picture_width) / per_depth;
}

EyePair choose_eyes(const Frustum& middle, float picture_height, const DepthRange& visible,
                    const DepthSettings& settings, const std::optional<float>& screen)
{
    const float nearest = 1.0f / visible.near, farthest = 1.0f / visible.far;
    EyePair pair;
    pair.convergence =
        screen ? 1.0f / std::max(*screen, 1e-6f * middle.z_far) : std::lerp(nearest, farthest, DepthSettings::usual);
    // As large as the scene is on the screen, the eyes are apart in it.
    const float height = 2.0f * middle.half.y() / pair.convergence;
    pair.distance = settings.eye_distance * height / std::max(picture_height, 1.0f);
    if (settings.limited)
    {
        const float most = settings.most_depth * 2.0f * middle.half.x();
        // (a window may be far from everything: up to as far as the settings can move the scene)
        const float off = std::max(std::abs(pair.convergence - nearest), std::abs(pair.convergence - farthest));
        pair.distance = std::min(pair.distance,
                                 most / std::max({nearest - farthest, off / DepthSettings::most, 1e-12f * farthest}));
    }
    if (!screen)
    {
        const float width = std::max(picture_height, 1.0f) * middle.half.x() / middle.half.y();
        pair.convergence = choose_convergence(middle, width, pair.distance, visible, settings);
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
    const float depth = std::max(1.0f + offset.z() * pair.convergence, 0.05f); // of the screen, from there
    Frustum eye = middle;
    eye.eye += (middle.orientation * offset).cast<double>();
    eye.center = (middle.center - offset.head<2>() * pair.convergence) / depth;
    eye.half = middle.half / depth;
    return eye;
}

CommonPicture common_picture(const std::array<Frustum, 2>& eyes, float convergence, float aspect)
{
    CommonPicture out;
    Frustum& middle = out.middle;
    middle = eyes[0];
    middle.eye = 0.5 * (eyes[0].eye + eyes[1].eye);
    middle.orientation = eyes[0].orientation.slerp(0.5f, eyes[1].orientation).normalized();

    // A point of the screen (as at depth 1 from the middle, x right, y up) in the picture of an eye.
    const auto see = [&](const Frustum& eye, const Vector2f& at) {
        const Vector3f p = middle.orientation * Vector3f(at.x(), at.y(), -1.0f);
        const Vector3f q =
            eye.orientation.conjugate() * Vector3f(p + convergence * (middle.eye - eye.eye).cast<float>());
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

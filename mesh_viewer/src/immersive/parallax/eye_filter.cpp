#include "eye_filter.hpp"

#include <algorithm>
#include <cmath>

namespace mesh_tools::viewer::parallax
{

namespace
{
// Tuned on a recorded walk in front of a webcam: with 60 ms to predict, half the error of no
// prediction while moving, and no more jitter while standing still.
constexpr float process_noise = 400.0f; // mm / s^1.5
constexpr float side_noise = 3.0f;      // mm per meter of distance
constexpr float depth_noise = 12.0f;    // mm per square meter

float smooth_ramp(float x, float lo, float hi)
{
    const float t = std::clamp((x - lo) / (hi - lo), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}
} // namespace

void EyeFilter::add(const Eigen::Vector3f& position, double time, float smoothing)
{
    const float dt = static_cast<float>(time - m_time);
    if (!m_valid || dt <= 0.0f || dt > 0.5f || smoothing <= 0.0f)
    {
        const bool follow = m_valid && smoothing <= 0.0f && dt > 0.0f && dt <= 0.5f;
        m_velocity = follow ? Eigen::Vector3f((position - m_position) / dt) : Eigen::Vector3f::Zero();
        m_position = position;
        m_pp = Eigen::Array3f::Constant(25.0f);
        m_pv = Eigen::Array3f::Zero();
        m_vv = Eigen::Array3f::Constant(follow ? 1.0f : 250000.0f);
        m_time = time;
        m_valid = true;
        return;
    }
    m_time = time;
    // predict
    const float q = process_noise * process_noise;
    m_position += m_velocity * dt;
    m_pp += 2.0f * dt * m_pv + dt * dt * m_vv + q * dt * dt * dt / 3.0f;
    m_pv += dt * m_vv + q * dt * dt / 2.0f;
    m_vv += q * dt;
    // correct
    const float meters = std::max(position.z(), 200.0f) * 1e-3f;
    const Eigen::Array3f sigma =
        smoothing * Eigen::Array3f(side_noise * meters, side_noise * meters, depth_noise * meters * meters);
    const Eigen::Array3f s = m_pp + sigma.square();
    const Eigen::Array3f k = m_pp / s, kv = m_pv / s;
    const Eigen::Array3f innovation = (position - m_position).array();
    m_position.array() += k * innovation;
    m_velocity.array() += kv * innovation;
    m_vv -= kv * m_pv;
    m_pp *= 1.0f - k;
    m_pv *= 1.0f - k;
}

Eigen::Vector3f EyeFilter::velocity() const
{
    if (!m_valid)
    {
        return Eigen::Vector3f::Zero();
    }
    const float side = smooth_ramp(m_velocity.head<2>().norm() / std::sqrt(m_vv[0] + m_vv[1]), 0.5f, 2.0f);
    const float depth = smooth_ramp(std::abs(m_velocity.z()) / std::sqrt(m_vv[2]), 0.5f, 2.0f);
    return {m_velocity.x() * side, m_velocity.y() * side, m_velocity.z() * depth};
}

Eigen::Vector3f EyeFilter::predict(double time) const
{
    const float ahead = static_cast<float>(std::clamp(time - m_time, 0.0, 0.2));
    return m_position + velocity() * ahead;
}

} // namespace mesh_tools::viewer::parallax

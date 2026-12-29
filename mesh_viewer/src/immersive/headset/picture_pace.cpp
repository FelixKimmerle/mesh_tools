#include "picture_pace.hpp"

#include <algorithm>
#include <cmath>

namespace mesh_tools::viewer::headset
{

namespace
{

constexpr double window_share = 0.8; // for the pictures and the window together
constexpr double step = 0.02;        // of the resolution
constexpr double reserve = 0.96;     // aim a bit lower, so that it does not go up and down all the time
constexpr int settled = 40;          // pictures until a change shows in the (smoothed) time
constexpr int calm = 90;             // and before it gets larger again
constexpr int busy_interval = 4;

constexpr double least_share = 0.5; // if this is too much, too, fewer pixels do not help
constexpr double share_step = 0.03;
constexpr int watched = 150;     // pictures without a late one before it takes more
constexpr int too_late = 3;      // of `watched` (one or two happen for all kinds of reasons)
constexpr int remembered = 5000; // pictures: about a minute

} // namespace

void PicturePace::add(double gpu_ms, double period_ms, bool late)
{
    if (gpu_ms > 0.0 && period_ms > 0.0)
    {
        m_gpu_ms = gpu_ms;
        m_period_ms = period_ms;
        ++m_pictures;
        learn(late);
    }
}

void PicturePace::learn(bool late)
{
    if (m_limit_for > 0 && --m_limit_for == 0)
    {
        m_limit = most_share;
    }
    if (m_pictures < settled)
    {
        return;
    }
    const double used = m_gpu_ms / m_period_ms;
    ++m_watched;
    m_late += late ? 1 : 0;
    if (m_late >= too_late)
    {
        if (used > least_share)
        {
            m_share = std::max(least_share, std::min(m_share, used) - share_step);
            m_limit = m_share;
            m_limit_for = remembered;
        }
        m_watched = m_late = 0;
    }
    else if (m_watched >= watched)
    {
        // (only if this much was really used)
        if (m_late == 0 && used > 0.88 * m_share)
        {
            m_share = std::min(m_limit, m_share + share_step);
        }
        m_watched = m_late = 0;
    }
}

void PicturePace::restart()
{
    m_pictures = m_watched = m_late = 0;
    m_gpu_ms = 0.0;
}

float PicturePace::next_resolution(float now)
{
    if (now != m_resolution)
    {
        m_resolution = now;
        m_pictures = 0;
    }
    const float most = std::min(now, 1.0f);
    const double budget = m_share * m_period_ms;
    if (m_gpu_ms <= 0.0)
    {
        return most;
    }
    // As if all of the work were for pixels. It is not, so this may take more than one change.
    const double fitting = step * std::floor(now * std::sqrt(reserve * budget / m_gpu_ms) / step + 1e-6);
    if (m_gpu_ms > budget && m_pictures >= settled)
    {
        return static_cast<float>(std::max(double(std::min(least, now)), std::min(fitting, double(most))));
    }
    if (now < 1.0f && m_pictures >= calm && fitting > now + 0.5 * step)
    {
        return static_cast<float>(std::min(1.0, fitting));
    }
    return most;
}

int PicturePace::window_interval(int wanted, double window_ms) const
{
    const bool time_left = m_gpu_ms + window_ms <= window_share * m_period_ms;
    return std::max({wanted, 1, time_left || m_period_ms == 0.0 ? 1 : busy_interval});
}

} // namespace mesh_tools::viewer::headset

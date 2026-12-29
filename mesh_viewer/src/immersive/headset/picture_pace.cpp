#include "picture_pace.hpp"

#include <algorithm>
#include <cmath>

namespace mesh_tools::viewer::headset
{

namespace
{

constexpr double step = 0.02;    // of the resolution
constexpr double reserve = 0.97; // aim a bit lower, so that it does not go up and down all the time
constexpr int settled = 40;      // pictures until a change shows in the (smoothed) time
constexpr int calm = 50;         // and before it gets larger again
constexpr int busy_interval = 4;

constexpr double least_share = 0.5; // if this is too much, too, fewer pixels do not help
constexpr double step_up = 0.03;
constexpr double most_step_down = 0.16;
constexpr int watched = 150;     // pictures without a late one before it takes more
constexpr int too_late = 3;      // of `watched` (one or two happen for all kinds of reasons)
constexpr int remembered = 5000; // pictures: about a minute

} // namespace

void PicturePace::set_budget(double share, float most_resolution)
{
    m_most = most_resolution;
    if (share != m_budget)
    {
        m_budget = m_share = share;
        m_step = first_step;
        m_limit = 1.0;
        m_limit_for = m_excused = m_watched = m_late = 0;
    }
}

void PicturePace::add(double gpu_ms, double period_ms, bool late, double window_ms)
{
    if (gpu_ms > 0.0 && period_ms > 0.0)
    {
        m_gpu_ms = gpu_ms;
        m_period_ms = period_ms;
        m_window_ms = window_ms;
        ++m_pictures;
        learn(late);
    }
}

void PicturePace::learn(bool late)
{
    if (m_limit_for > 0 && --m_limit_for == 0)
    {
        m_limit = 1.0;
    }
    m_excused = std::max(0, m_excused - 1);
    if (m_pictures < settled)
    {
        return;
    }
    ++m_watched;
    m_late += late ? 1 : 0;
    // Only what is late while the GPU does as much as it may says something about that: if it does less, it was
    // something else, and if it does more, it is about to get fewer pixels anyway.
    const double used = m_gpu_ms / allowed_ms();
    const bool telling = used > 0.85 && used < 1.1;
    const double least = std::min(least_share, m_budget);
    if (m_excused > 0)
    {
        if (m_watched >= watched)
        {
            if (telling && double(m_late) / m_watched > 2.0 * m_late_anyway + 0.02)
            {
                m_share = m_limit = least; // (it did help)
                m_limit_for = remembered;
                m_excused = 0;
            }
            m_watched = m_late = 0;
        }
    }
    else if (m_late >= too_late && telling)
    {
        if (m_share > least + 1e-6)
        {
            m_limit = m_share - 0.02;
            m_limit_for = remembered;
            m_share = std::max(least, m_share - m_step);
            m_step = std::min(2.0 * m_step, most_step_down);
        }
        else
        {
            m_late_anyway = double(m_late) / m_watched;
            m_excused = remembered;
            m_share = m_budget;
            m_step = first_step;
            m_limit = 1.0;
            m_limit_for = 0;
        }
        m_watched = m_late = 0;
    }
    else if (m_watched >= watched)
    {
        if (m_late == 0 && telling)
        {
            m_share = std::max(m_share, std::min({m_limit, m_budget, m_share + step_up}));
            m_step = first_step;
        }
        m_watched = m_late = 0;
    }
}

void PicturePace::restart()
{
    m_pictures = m_watched = m_late = 0;
    m_gpu_ms = 0.0;
}

// (the window comes on top of a picture: both have to fit)
double PicturePace::allowed_ms() const
{
    return std::max(m_share * m_period_ms - m_window_ms, 0.5 * m_share * m_period_ms);
}

float PicturePace::next_resolution(float now)
{
    if (now != m_resolution)
    {
        m_resolution = now;
        m_pictures = 0;
    }
    const float most = std::min(now, m_most);
    if (m_gpu_ms <= 0.0)
    {
        return most;
    }
    // As if all of the work were for pixels. It is not, so this may take more than one change.
    const double fitting = step * std::floor(now * std::sqrt(reserve * allowed_ms() / m_gpu_ms) / step + 1e-6);
    if (m_gpu_ms > allowed_ms() && m_pictures >= settled)
    {
        return static_cast<float>(std::max(double(std::min(least, now)), std::min(fitting, double(most))));
    }
    if (now < m_most && m_pictures >= calm && fitting > now + 0.5 * step)
    {
        return static_cast<float>(std::min(double(m_most), fitting));
    }
    return most;
}

int PicturePace::window_interval(int wanted) const
{
    const bool time_left = m_gpu_ms + m_window_ms <= (m_share + 0.05) * m_period_ms;
    return std::max({wanted, 1, time_left || m_period_ms == 0.0 ? 1 : busy_interval});
}

} // namespace mesh_tools::viewer::headset

#include "picture_pace.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace mesh_tools::viewer::headset
{

namespace
{

constexpr double step = 0.02;    // of the resolution
constexpr double reserve = 0.97; // aim a bit lower, so that it does not go up and down all the time
constexpr int settled = 40;      // pictures until a change shows in the (smoothed) time
constexpr int calm = 50;         // and before it gets larger again
constexpr int soon = 15;         // if it is far too much
constexpr double far_too_much = 1.35;
constexpr double enough = 0.92;    // of what it may use: not worth a change
constexpr double free_up_to = 0.5; // of the time: up to there in one go, then in small steps, to see it coming
constexpr double most_more = 1.12; // time for a picture, in one of them
constexpr int busy_interval = 4;

constexpr double least_share = 0.5; // if this is too much, too, fewer pixels do not help
constexpr double step_up = 0.03;
constexpr double most_step_down = 0.16;
constexpr int watched = 150;     // pictures without a late one before it takes more
constexpr int too_late = 3;      // of `watched` (one or two happen for all kinds of reasons)
constexpr int remembered = 5000; // pictures: about a minute
constexpr int first_time = 1000;
constexpr int longest = 40000;
constexpr int seconds = 360; // pictures: about five of them

// When the GPU does the work of others at the same time
constexpr double out_of_line = 1.3; // times what the pixels explain
constexpr int suspicious = 1000;    // pictures
constexpr int soon_after = 150;
constexpr double same_share = 0.08;
constexpr double most_distance = 0.15;
constexpr int again_after = 20;  // pictures
constexpr double too_much = 1.2; // of the time, both together
constexpr double least_crowded = 0.35;
constexpr double distance = 0.04; // of the share to where that begins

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
        m_remember = first_time;
        m_crowded_at = 0.0;
        m_crowded = false;
    }
}

void PicturePace::set_others(double share)
{
    if (share <= 0.01)
    {
        m_others_now = m_others = m_others_before = 0.0;
        m_others_for = 0;
        return;
    }
    m_others_now = share;
    if (m_others_for == 0)
    {
        m_others = m_others_before = share;
    }
    else if (m_others_for >= seconds)
    {
        m_others_before = m_others;
        m_others = share;
        m_others_for = 0;
    }
    m_others = std::min(m_others, share);
    ++m_others_for;
}

void PicturePace::add(double gpu_ms, double period_ms, bool late, double window_ms)
{
    if (gpu_ms > 0.0 && period_ms > 0.0)
    {
        m_gpu_ms = gpu_ms;
        m_period_ms = period_ms;
        m_window_ms = window_ms;
        ++m_pictures;
        if (m_pictures == settled)
        {
            compare();
        }
        learn(late);
    }
}

double PicturePace::room() const
{
    return 1.0 - std::min(m_others, m_others_before) - distance - m_distance;
}

void PicturePace::look_at_both()
{
    if (m_others_now <= 0.0)
    {
        return;
    }
    if ((m_gpu_ms + m_window_ms) / m_period_ms + m_others_now > too_much)
    {
        const bool own = m_gpu_ms > 1.15 * allowed_ms();     // (else it may be from before: it is measured rarely)
        if (own && m_crowded && m_crowded_for > again_after) // (although it stayed below)
        {
            m_distance = std::min(m_distance + 0.5 * distance, most_distance);
            m_limit_for = std::max(m_limit_for, m_remember);
            m_share = m_limit = std::clamp(room(), std::min(least_crowded, m_budget), m_share);
        }
        m_crowded_for = own ? 0 : m_crowded_for;
        crowded(room());
    }
    else if (m_crowded && room() > m_share)
    {
        m_share = m_limit = std::min(room(), m_budget); // (now that it is not, it shows how much there is)
    }
}

void PicturePace::compare()
{
    const float before = std::exchange(m_before, 0.0f);
    if (m_others_now > 0.0 || before <= 0.0f || m_resolution <= 0.0f || before == m_resolution)
    {
        return;
    }
    // (work that does not depend on the pixels makes it change less than this, never more)
    const double pixels = std::pow(double(m_resolution) / before, 2.0);
    const double expected = m_before_ms * pixels;
    if (pixels > 1.0 && m_gpu_ms > out_of_line * expected && m_gpu_ms + m_window_ms > free_up_to * m_period_ms)
    {
        suspect(1, (m_before_ms + m_window_ms) / m_period_ms);
    }
    else if (pixels < 1.0 && m_gpu_ms * out_of_line < expected)
    {
        suspect(-1, (m_gpu_ms / pixels + m_window_ms) / m_period_ms - distance);
    }
}

// (Coming closer to the scene just now looks the same. But hardly both ways within a few seconds, or the same way again
// at the same place.)
void PicturePace::suspect(int direction, double share)
{
    const bool both = m_suspect == -direction && m_suspect_for > suspicious - soon_after;
    const bool again =
        m_suspect == direction && m_suspect_for > 0 && std::abs(share - m_suspect_share) < 0.5 * same_share;
    if (both || again)
    {
        crowded(std::min(share, m_suspect_share));
    }
    m_suspect = direction;
    m_suspect_share = share;
    m_suspect_for = suspicious;
}

void PicturePace::crowded(double share)
{
    if (share < m_share)
    {
        m_share = m_limit = std::max(share, std::min(least_crowded, m_budget));
        m_crowded = true;
        // (the scene may have moved meanwhile: only the same result again and again counts for long)
        m_remember = std::abs(share - m_crowded_at) < same_share ? std::min(2 * m_remember, longest) : first_time;
        m_crowded_at = share;
        m_limit_for = m_remember;
        m_excused = m_watched = m_late = 0;
        m_step = first_step;
    }
}

void PicturePace::learn(bool late)
{
    if (m_limit_for > 0 && --m_limit_for == 0)
    {
        m_limit = 1.0;
        m_crowded = false;
    }
    m_excused = std::max(0, m_excused - 1);
    m_suspect_for = std::max(0, m_suspect_for - 1);
    ++m_crowded_for;
    look_at_both(); // (also while a change has not settled: soon it is over)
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
    const double least = std::min(m_crowded ? least_crowded : least_share, m_budget);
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
        else if (!m_crowded)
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
            if (m_share == m_budget)
            {
                m_remember = first_time;
                m_distance = 0.0;
            }
        }
        m_watched = m_late = 0;
    }
}

void PicturePace::restart()
{
    m_pictures = m_watched = m_late = 0;
    m_gpu_ms = 0.0;
    m_before = 0.0f;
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
        m_before = m_pictures >= soon ? m_resolution : 0.0f; // (else what a picture took is not known)
        m_before_ms = m_gpu_ms;
        m_resolution = now;
        m_pictures = 0;
    }
    const float most = std::min(now, m_most);
    if (m_gpu_ms <= 0.0)
    {
        return most;
    }
    // As if all of the work were for pixels. It is not, so this may take more than one change.
    const auto fitting = [&](double ms) { return step * std::floor(now * std::sqrt(ms / m_gpu_ms) / step + 1e-6); };
    const bool far_off = m_gpu_ms > far_too_much * allowed_ms() && m_pictures >= soon;
    if (far_off || (m_gpu_ms > allowed_ms() && m_pictures >= settled))
    {
        compare(); // (it may allow less now)
        const double less = std::min(fitting(reserve * allowed_ms()), double(most));
        return static_cast<float>(std::max(double(std::min(least, now)), less));
    }
    if (now < m_most && m_pictures >= calm && m_gpu_ms < enough * allowed_ms())
    {
        const double ms = std::max(free_up_to * m_period_ms - m_window_ms, most_more * m_gpu_ms);
        const double more = fitting(std::min(reserve * allowed_ms(), ms));
        return static_cast<float>(std::min(double(m_most), std::max(more, double(now))));
    }
    return most;
}

int PicturePace::window_interval(int wanted) const
{
    const bool time_left = m_gpu_ms + m_window_ms <= (m_share + 0.05) * m_period_ms;
    return std::max({wanted, 1, time_left || m_period_ms == 0.0 ? 1 : busy_interval});
}

} // namespace mesh_tools::viewer::headset

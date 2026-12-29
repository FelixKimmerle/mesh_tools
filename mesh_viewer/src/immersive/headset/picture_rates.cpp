#include "picture_rates.hpp"

#include <algorithm>
#include <cmath>

namespace mesh_tools::viewer::headset
{

std::vector<PictureRate> picture_rates(std::span<const float> offered)
{
    std::vector<PictureRate> out;
    const bool calm = std::any_of(offered.begin(), offered.end(), [](float r) { return r >= least_display_rate; });
    for (const int every : {1, 2}) // (first those without a trick)
    {
        for (const float rate : offered)
        {
            if (calm && rate < least_display_rate)
            {
                continue;
            }
            const PictureRate r{rate, every};
            const bool there = std::any_of(out.begin(), out.end(), [&](const PictureRate& other) {
                return std::abs(other.drawn() - r.drawn()) < 1.0f;
            });
            if (r.drawn() > least_picture_rate - 0.5f && !there)
            {
                out.push_back(r);
            }
        }
    }
    std::sort(out.begin(), out.end(), [](const auto& a, const auto& b) { return a.drawn() < b.drawn(); });
    return out;
}

PictureRate nearest_rate(std::span<const float> offered, float wanted)
{
    const std::vector<PictureRate> all = picture_rates(offered);
    if (wanted <= 0.0f || all.empty())
    {
        return {};
    }
    return *std::min_element(all.begin(), all.end(), [&](const PictureRate& a, const PictureRate& b) {
        return std::abs(a.drawn() - wanted) < std::abs(b.drawn() - wanted);
    });
}

} // namespace mesh_tools::viewer::headset

#pragma once

#include <span>
#include <vector>

namespace mesh_tools::viewer::headset
{

// How many pictures per second to draw. A headset offers only some rates (a Quest 2: 60, 72, 80, 90, 120). For lower
// ones, only every second of its pictures is drawn, and shown twice: the headset still turns it with the head each
// time, so looking around stays smooth; only what moves in it moves in larger steps.
//
// 60 is always done like that (of 120): the displays are dark between two pictures, which one sees as flicker at 60 per
// second. Headsets offer it for films only.
struct PictureRate
{
    float headset = 0.0f; // its pictures per second, 0: whatever it does by itself
    int every = 1;        // draw every n-th of them

    float drawn() const
    {
        return headset / float(every);
    }
    bool operator==(const PictureRate&) const = default;
};

constexpr float least_picture_rate = 40.0f; // (below it is no fun)
constexpr float least_display_rate = 70.0f; // (below it flickers)

// What can be chosen, from slow to fast. `offered`: by the headset.
std::vector<PictureRate> picture_rates(std::span<const float> offered);
// The one that comes closest. `wanted` 0: {}.
PictureRate nearest_rate(std::span<const float> offered, float wanted);

} // namespace mesh_tools::viewer::headset

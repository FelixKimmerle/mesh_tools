#pragma once

#include <deque>
#include <string>

namespace mesh_tools::viewer::headset
{

struct PictureTime
{
    double interval_ms = 0.0; // since the picture before, as the headset shows them
    double period_ms = 0.0;   // that it should have been
    double cpu_ms = 0.0;      // for this program, without waiting
    double gpu_ms = 0.0;      // the same (of a few pictures before: it is known later)
    // On top of that, if the window on the monitor was drawn after it
    double window_cpu_ms = 0.0;
    double window_gpu_ms = 0.0;
    bool late = false; // the headset had to show the one before longer

    double window_ms() const
    {
        return window_cpu_ms + window_gpu_ms;
    }
};

// Of the pictures in the last seconds, to see what makes them late.
class PictureTimes
{
  public:
    static constexpr double seconds = 10.0;

    void add(const PictureTime& picture);
    void clear();

    const std::deque<PictureTime>& recent() const
    {
        return m_recent;
    }
    int late() const // of them
    {
        return m_late;
    }

  private:
    std::deque<PictureTime> m_recent;
    double m_ms = 0.0; // all of them
    int m_late = 0;
};

// What the graphics card does for the headset's software (it warps and encodes the pictures), per picture.
// 0: not known.
struct RuntimeWork
{
    double gpu_ms = 0.0;
    double encoder_ms = 0.0;
};

// Who is to blame, in a sentence or two.
std::string picture_verdict(const PictureTimes& times, const RuntimeWork& runtime);

} // namespace mesh_tools::viewer::headset

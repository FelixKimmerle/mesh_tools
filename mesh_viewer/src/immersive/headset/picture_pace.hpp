#pragma once

namespace mesh_tools::viewer::headset
{

// Keeps the headset's pictures on time: fewer pixels while the GPU needs too long for them, and a window that is
// drawn less often while there is no time left for it. A picture that is a bit blurred is better than one that comes
// too late: the whole room judders then.
//
// The pictures do not get all of the time: the runtime warps and encodes each of them, on the same GPU. How much that
// takes is not known, so it tries: a bit more time while no picture is late, less as soon as some are.
class PicturePace
{
  public:
    static constexpr float least = 0.6f; // a resolution lower than this is up to the user

    // After every picture. `gpu_ms`: what the GPU needs for both eyes (smoothed, 0: unknown),
    // `period_ms`: the time between two pictures, `late`: this one was.
    void add(double gpu_ms, double period_ms, bool late = false);
    // The next pictures are drawn in another way: what they need is not known yet.
    void restart();

    // The resolution for the next ones, relative to the recommended one, at most 1. `now`: of the last one, which
    // may come from the user.
    float next_resolution(float now);

    // The window is drawn with every n-th picture. `wanted`: if there is time for it; `window_ms`: what the GPU needs
    // for the 3D views in it.
    int window_interval(int wanted, double window_ms) const;

    // Of the time, for the pictures.
    double share() const
    {
        return m_share;
    }

  private:
    void learn(bool late);

    float m_resolution = 0.0f;
    int m_pictures = 0; // with it
    double m_gpu_ms = 0.0;
    double m_period_ms = 0.0;

    static constexpr double first_share = 0.7, most_share = 0.85;
    double m_share = first_share;
    double m_limit = most_share; // of m_share: more was too much
    int m_limit_for = 0;         // so many more pictures
    int m_watched = 0;           // pictures since it was changed or confirmed
    int m_late = 0;              // of these
};

} // namespace mesh_tools::viewer::headset

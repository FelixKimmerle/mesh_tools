#pragma once

namespace mesh_tools::viewer::headset
{

// Keeps the headset's pictures on time and uses the time there is: as many pixels as the GPU can draw in its share of
// the time between two pictures, and a window that is drawn less often while there is no time left for it. A picture
// that is a bit blurred is better than one that comes too late: the whole room judders then.
//
// How large that share may be is up to the user (set_budget()). The runtime warps and encodes each picture on the same
// GPU, and how much that takes is not known. So as soon as pictures are late although the GPU kept to its share, it
// tries less, and slowly more again. If even the least does not help, the GPU is not the reason: then it goes back.
//
// The GPU does both at the same time as soon as they do not fit one after the other, and each slows down the other: a
// few more pixels, and a picture takes twice as long. Whoever takes that for the price of the pixels goes far down,
// finds a lot of time there, goes up again, and so on, every second. So it stays below that for a while. If it is known
// how long the GPU works for the runtime (set_others()), both together show it. If not, it looks at what a change of
// the resolution has done: if the time changed by much more than the pixels did, it was too crowded.
class PicturePace
{
  public:
    static constexpr float least = 0.6f; // a resolution lower than this is up to the user
    static constexpr double default_budget = 0.85;

    // Share of the time between two pictures for the pictures and the window together, and the largest resolution.
    void set_budget(double share, float most_resolution);

    // Before add(): share of the time that the GPU works for the runtime. 0: not known.
    void set_others(double share);

    // After every picture. `gpu_ms`: what the GPU needs for both eyes (smoothed, 0: unknown),
    // `period_ms`: the time between two pictures, `late`: this one was, `window_ms`: for the 3D views in the window.
    void add(double gpu_ms, double period_ms, bool late = false, double window_ms = 0.0);
    // The next pictures are drawn in another way: what they need is not known yet.
    void restart();

    // The resolution for the next ones, relative to the recommended one. `now`: of the last one, which may come from
    // the user.
    float next_resolution(float now);

    // The window is drawn with every n-th picture. `wanted`: if there is time for it.
    int window_interval(int wanted) const;

    // Of all the time, at the moment: the budget, or less.
    double share() const
    {
        return m_share;
    }

  private:
    double room() const; // that the runtime leaves
    void look_at_both(); // with the runtime
    void learn(bool late);
    void compare();                            // with the resolution before
    void suspect(int direction, double share); // perhaps too crowded with more than this
    void crowded(double share);                // for sure
    double allowed_ms() const;                 // for the pictures of the eyes

    double m_budget = default_budget;
    float m_most = 1.0f;

    float m_resolution = 0.0f;
    int m_pictures = 0; // with it
    double m_gpu_ms = 0.0;
    double m_window_ms = 0.0;
    double m_period_ms = 0.0;
    double m_others_now = 0.0;
    double m_distance = 0.0; // more, to where it gets too crowded
    int m_crowded_for = 0;   // pictures since it was, the last time
    // The least in the last seconds, and in those before (it takes longer while it is too crowded)
    double m_others = 0.0;
    double m_others_before = 0.0;
    int m_others_for = 0; // pictures in m_others

    static constexpr double first_step = 0.04;
    double m_share = default_budget;
    double m_step = first_step; // the next one down
    double m_limit = 1.0;       // of m_share: more was too much
    int m_limit_for = 0;        // so many more pictures
    int m_remember = 0;         // the next one: longer each time it is confirmed
    double m_crowded_at = 0.0;  // the last time
    int m_suspect = 0;          // it was too crowded after going up (1) or before going down (-1), perhaps
    int m_suspect_for = 0;      // so many more pictures
    double m_suspect_share = 0.0;
    bool m_crowded = false;     // that is why there is a limit
    float m_before = 0.0f;      // the resolution before this one (0: do not compare)
    double m_before_ms = 0.0;   // what a picture took with it
    int m_excused = 0;          // so many more pictures may be late: the GPU is not the reason
    double m_late_anyway = 0.0; // share of the pictures that were, with the least the GPU can do
    int m_watched = 0;          // pictures since it was changed or confirmed
    int m_late = 0;             // of these
};

} // namespace mesh_tools::viewer::headset

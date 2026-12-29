#include "picture_times.hpp"

#include <algorithm>

namespace mesh_tools::viewer::headset
{

void PictureTimes::add(const PictureTime& picture)
{
    m_recent.push_back(picture);
    m_ms += picture.interval_ms;
    m_late += picture.late ? 1 : 0;
    while (m_ms > 1e3 * seconds && m_recent.size() > 1)
    {
        m_ms -= m_recent.front().interval_ms;
        m_late -= m_recent.front().late ? 1 : 0;
        m_recent.pop_front();
    }
}

void PictureTimes::clear()
{
    *this = {};
}

std::string picture_verdict(const PictureTimes& times, const RuntimeWork& runtime)
{
    if (times.recent().empty())
    {
        return "";
    }
    const double period = times.recent().back().period_ms;
    if (runtime.encoder_ms > 0.95 * period)
    {
        return "The encoder for the video has hardly any time left: lower the picture rate, or let the headset's "
               "software send fewer pixels.";
    }
    if (times.late() == 0)
    {
        return "All in time. If it stutters anyway, it is the encoding, the network or the headset.";
    }
    // The most work around the late ones: before, because that is the reason, and after, because the time of the
    // graphics card is known a few pictures later.
    const std::deque<PictureTime>& all = times.recent();
    double most_cpu = 0.0, most_gpu = 0.0, without_window = 0.0;
    for (size_t i = 0; i < all.size(); ++i)
    {
        if (!all[i].late)
        {
            continue;
        }
        double cpu = 0.0, gpu = 0.0, eyes = 0.0;
        for (size_t k = i - std::min<size_t>(i, 2); k < std::min(i + 5, all.size()); ++k)
        {
            const PictureTime& t = all[k];
            cpu = std::max(cpu, (t.cpu_ms + t.window_cpu_ms) / t.period_ms);
            gpu = std::max(gpu, (t.gpu_ms + t.window_gpu_ms) / t.period_ms);
            eyes = std::max(eyes, std::max(t.cpu_ms, t.gpu_ms) / t.period_ms);
        }
        most_cpu += cpu / times.late();
        most_gpu += gpu / times.late();
        without_window += eyes / times.late();
    }
    constexpr double enough = 0.85; // of the time for a picture
    if (std::max(most_cpu, most_gpu) > enough && without_window < 0.75)
    {
        return "Late because of the view on the monitor: switch it off or draw it less often.";
    }
    if (most_gpu > enough || most_gpu + most_cpu > 1.2)
    {
        return most_gpu >= most_cpu ? "Late because of the graphics card: lower the resolution or the picture rate."
                                    : "Late because of the processor.";
    }
    if (most_cpu > enough)
    {
        return "Late because of the processor.";
    }
    if (runtime.gpu_ms > 0.0 && runtime.gpu_ms / period + most_gpu > enough)
    {
        return "Late because the graphics card also warps and encodes for the headset: lower the resolution or the "
               "picture rate.";
    }
    return "Late, but not because of drawing: something else on this computer, or the headset's software.";
}

} // namespace mesh_tools::viewer::headset

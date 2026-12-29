#pragma once

#include <condition_variable>
#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace mesh_tools::viewer
{

// Time of the graphics card, in ms per second.
struct GpuLoad
{
    double drawing = 0.0; // with everything that is computed on it
    double video = 0.0;   // its encoder and decoder
};

// What the graphics card does for some other programs, as the drivers in Linux tell it (/proc/<pid>/fdinfo: amdgpu,
// i915). Nothing is known on Windows, with other drivers, or about programs of another user.
class GpuLoadOfOthers
{
  public:
    // Names of their processes. Looks every half a second, in the background (it takes a few ms).
    explicit GpuLoadOfOthers(std::vector<std::string> programs);
    ~GpuLoadOfOthers();
    GpuLoadOfOthers(const GpuLoadOfOthers&) = delete;
    GpuLoadOfOthers& operator=(const GpuLoadOfOthers&) = delete;

    GpuLoad load() const; // all of them together, zero: nothing known

  private:
    void watch();

    std::vector<std::string> m_programs;
    mutable std::mutex m_mutex;
    std::condition_variable m_wake;
    bool m_stop = false;
    GpuLoad m_load;
    std::thread m_thread;
};

// One file in /proc/<pid>/fdinfo. Several of them can be about the same client.
struct GpuClient
{
    std::string id; // empty: not about a graphics card
    uint64_t drawing_ns = 0;
    uint64_t video_ns = 0;
};
GpuClient parse_gpu_client(const std::string& text);

} // namespace mesh_tools::viewer

#pragma once

#include <volk.h>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

class VulkanContext;

// GPU time of the sections of a command buffer, measured with timestamp queries.
//
//   timer.begin(cb);              // outside a render pass
//   ... record pass A ...
//   timer.mark(cb, "A");          // A = time since begin()
//   ... record pass B ...
//   timer.mark(cb, "B");          // B = time since the mark "A"
//
// Results arrive a few frames later (no stalls: a ring of query pools, read only once
// the GPU finished them) and are smoothed. Timestamps are taken at the bottom of the
// pipe, so a section is the time between the GPU finishing the previous section and
// finishing this one; overlapping work is attributed to the later section.
class GpuTimer
{
  public:
    static constexpr uint32_t max_marks = 32;

    explicit GpuTimer(const VulkanContext& ctx);
    ~GpuTimer();

    GpuTimer(const GpuTimer&) = delete;
    GpuTimer& operator=(const GpuTimer&) = delete;

    bool supported() const
    {
        return m_supported;
    }

    // Starts the frame's measurement: collects finished older frames, resets a pool.
    void begin(VkCommandBuffer cb);
    // Ends the section `name` (a string literal or other storage outliving the timer).
    void mark(VkCommandBuffer cb, const char* name);

    struct Section
    {
        const char* name = "";
        double ms = 0.0;      // smoothed (exponential moving average)
        double last_ms = 0.0; // most recent frame
    };
    // Sections of the latest measured frame, in recording order; total_ms() is their sum.
    const std::vector<Section>& sections() const
    {
        return m_sections;
    }
    double total_ms() const;
    double last_total_ms() const; // not smoothed
    // Number of frames measured so far (results are valid when > 0).
    uint64_t frames() const
    {
        return m_frames;
    }

  private:
    struct Slot
    {
        VkQueryPool pool = VK_NULL_HANDLE;
        std::vector<const char*> names; // one per mark
        bool pending = false;           // recorded, results not read yet
    };
    void collect(Slot& slot);

    const VulkanContext& m_ctx;
    bool m_supported = false;
    double m_ns_per_tick = 1.0;
    uint64_t m_valid_mask = ~uint64_t(0);
    std::array<Slot, 4> m_slots{}; // more than frames in flight: a slot is reused only once finished
    uint32_t m_current = 0;
    bool m_recording = false;
    std::vector<Section> m_sections;
    uint64_t m_frames = 0;
};

} // namespace mesh_tools::viewer

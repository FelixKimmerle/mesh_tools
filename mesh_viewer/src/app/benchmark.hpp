#pragma once

#include "vulkan/gpu_timer.hpp"

#include <array>
#include <map>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

// `--benchmark <frames>`: once everything is loaded, the camera orbits for that many
// frames while the CPU phases of every frame and the GPU passes are recorded; the
// summary goes to the log, then the application quits. Meant for comparing machines
// and changes (run it with --explode / --nodes / --labels ... for those code paths).
class Benchmark
{
  public:
    // CPU phases of a frame (milliseconds), in the order of Application::frame().
    enum Phase
    {
        Events,    // event polling, swapchain update
        SceneJobs, // finished background jobs (uploads), scene bounds
        Ui,        // ImGui frame (panels, overlays, picking), without:
        Labels,    // computing the id labels (compute_id_labels)
        DrawLists, // draw / highlight items
        Record,    // recording the viewport command buffer
        Submit,    // fence wait (GPU still busy with an older frame), ImGui pass, submit
        Present,   // platform windows, present
        num_phases
    };
    static constexpr std::array<const char*, num_phases> phase_names = {
        "events",          "scene jobs / uploads", "ui",     "id labels (compute)", "draw lists",
        "record viewport", "wait + submit",        "present"};

    explicit Benchmark(int frames) : m_frames(frames)
    {
    }

    int frames() const
    {
        return m_frames;
    }
    bool finished() const
    {
        return static_cast<int>(m_frame_ms.size()) >= m_frames;
    }

    // One measured frame: its CPU phases and the latest GPU results.
    void add_frame(const std::array<double, num_phases>& phases_ms, double frame_ms, const GpuTimer& gpu);

    // Logs the summary (averages, percentiles).
    void report(const std::string& title) const;

  private:
    int m_frames = 0;
    std::vector<double> m_frame_ms;
    std::array<std::vector<double>, num_phases> m_phase_ms;
    std::vector<double> m_gpu_total_ms;
    std::vector<std::string> m_gpu_order;             // section names in recording order
    std::map<std::string, std::vector<double>> m_gpu; // per section
};

} // namespace mesh_tools::viewer

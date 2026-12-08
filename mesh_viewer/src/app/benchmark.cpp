#include "benchmark.hpp"

#include "viewer_log.hpp"

#include <algorithm>
#include <numeric>

namespace mesh_tools::viewer
{

namespace
{
struct Stats
{
    double mean = 0.0, p50 = 0.0, p95 = 0.0, max = 0.0;
};

Stats stats(std::vector<double> v)
{
    Stats s;
    if (v.empty())
    {
        return s;
    }
    std::sort(v.begin(), v.end());
    s.mean = std::accumulate(v.begin(), v.end(), 0.0) / double(v.size());
    s.p50 = v[v.size() / 2];
    s.p95 = v[std::min(v.size() - 1, v.size() * 95 / 100)];
    s.max = v.back();
    return s;
}
} // namespace

void Benchmark::add_frame(const std::array<double, num_phases>& phases_ms, double frame_ms, const GpuTimer& gpu)
{
    m_frame_ms.push_back(frame_ms);
    for (size_t p = 0; p < num_phases; ++p)
    {
        m_phase_ms[p].push_back(phases_ms[p]);
    }
    if (gpu.frames() == 0)
    {
        return;
    }
    double total = 0.0;
    for (const GpuTimer::Section& s : gpu.sections())
    {
        if (!m_gpu.contains(s.name))
        {
            m_gpu_order.emplace_back(s.name);
        }
        m_gpu[s.name].push_back(s.last_ms);
        total += s.last_ms;
    }
    m_gpu_total_ms.push_back(total);
}

void Benchmark::report(const std::string& title) const
{
    const Stats frame = stats(m_frame_ms);
    viewer_log.info("Benchmark: {} ({} frames)", title, m_frame_ms.size());
    viewer_log.info("  {:<26} {:>8} {:>8} {:>8} {:>8}", "[ms]", "mean", "p50", "p95", "max");
    auto row = [](const std::string& name, const Stats& s) {
        viewer_log.info("  {:<26} {:8.3f} {:8.3f} {:8.3f} {:8.3f}", name, s.mean, s.p50, s.p95, s.max);
    };
    row("frame (CPU, wall clock)", frame);
    if (!m_frame_ms.empty())
    {
        const size_t slowest = size_t(std::max_element(m_frame_ms.begin(), m_frame_ms.end()) - m_frame_ms.begin());
        viewer_log.info(
            "  slowest frame: #{} ({:.1f} ms; phases {:.1f} / {:.1f} / {:.1f} ms in ui / record / wait+submit)",
            slowest, m_frame_ms[slowest], m_phase_ms[Ui][slowest], m_phase_ms[Record][slowest],
            m_phase_ms[Submit][slowest]);
    }
    for (size_t p = 0; p < num_phases; ++p)
    {
        row(std::string("  ") + phase_names[p], stats(m_phase_ms[p]));
    }
    if (m_gpu_total_ms.empty())
    {
        viewer_log.info("  GPU timestamps not supported");
        return;
    }
    row("viewport (GPU)", stats(m_gpu_total_ms));
    for (const std::string& name : m_gpu_order)
    {
        row("  " + name, stats(m_gpu.at(name)));
    }
    viewer_log.info("  -> {:.0f} FPS; the GPU part excludes the ImGui pass. 'wait + submit' high: GPU bound.",
                    frame.mean > 0.0 ? 1000.0 / frame.mean : 0.0);
}

} // namespace mesh_tools::viewer

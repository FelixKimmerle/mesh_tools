#pragma once

#include <atomic>
#include <chrono>
#include <future>
#include <mutex>
#include <string>
#include <string_view>

namespace mesh_tools::viewer
{

// Progress of one background job, written by the worker thread and read by
// the UI every frame. A negative fraction means "unknown" (e.g. while a file
// is being read): the UI shows an animated bar.
class JobProgress
{
  public:
    explicit JobProgress(std::string name) : m_name(std::move(name))
    {
    }

    void set(std::string_view stage, float fraction)
    {
        std::lock_guard lock(m_mutex);
        m_stage = stage;
        m_fraction = fraction;
    }

    struct Snapshot
    {
        std::string name;
        std::string stage;
        float fraction = -1.0f;
    };
    Snapshot snapshot() const
    {
        std::lock_guard lock(m_mutex);
        return {m_name, m_stage, m_fraction};
    }

    // Jobs younger than this are not shown: a bar that appears for a few frames only flickers
    // (e.g. filters rerunning and steps loading on every step of a playing time series). Set from
    // the Settings panel (AppSettings::progress_delay_ms, default 100 ms).
    static double show_after_seconds()
    {
        return s_show_after_seconds.load(std::memory_order_relaxed);
    }
    static void set_show_after_seconds(double seconds)
    {
        s_show_after_seconds.store(seconds, std::memory_order_relaxed);
    }
    bool visible() const
    {
        return std::chrono::steady_clock::now() - m_start >= std::chrono::duration<double>(show_after_seconds());
    }

  private:
    inline static std::atomic<double> s_show_after_seconds{0.1};
    mutable std::mutex m_mutex;
    std::string m_name;
    std::string m_stage = "Waiting";
    float m_fraction = -1.0f;
    std::chrono::steady_clock::time_point m_start = std::chrono::steady_clock::now();
};

// True once a background job (std::async) has its result; false for an empty future.
template <typename T> bool is_ready(const std::future<T>& f)
{
    return f.valid() && f.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
}

} // namespace mesh_tools::viewer

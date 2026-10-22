#pragma once

#include <atomic>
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

  private:
    mutable std::mutex m_mutex;
    std::string m_name;
    std::string m_stage = "Waiting";
    float m_fraction = -1.0f;
};

} // namespace mesh_tools::viewer

#pragma once

#include "log/sinks.hpp"

#include <imgui.h>

#include <cstdint>
#include <vector>

namespace mesh_tools::viewer
{

// The "Log" panel: shows the records of a RingBufferSink with level / text filters.
class LogPanel
{
  public:
    void draw(logging::RingBufferSink& sink, bool* open = nullptr);

  private:
    std::vector<logging::Record> m_records;
    uint64_t m_revision = UINT64_MAX;
    bool m_show[4] = {false, true, true, true}; // debug, info, warning, error
    bool m_auto_scroll = true;
    ImGuiTextFilter m_filter;
};

} // namespace mesh_tools::viewer

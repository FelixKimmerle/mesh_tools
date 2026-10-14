#pragma once

#include "log.hpp"

#include <cstddef>
#include <deque>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <vector>

namespace mesh_tools::logging
{

// Colored output to the terminal: info / debug to stdout, warnings / errors to stderr.
// Colors are disabled automatically when the stream is not a terminal.
class ConsoleSink : public Sink
{
  public:
    ConsoleSink();
    void write(const Record& record) override;
    void flush() override;

  private:
    bool m_color_stdout = false;
    bool m_color_stderr = false;
};

// Plain text log file. Creates parent directories.
class FileSink : public Sink
{
  public:
    explicit FileSink(const std::filesystem::path& path);
    void write(const Record& record) override;
    void flush() override;

    bool is_open() const
    {
        return m_file.is_open();
    }
    const std::filesystem::path& path() const
    {
        return m_path;
    }

    // "<directory>/<prefix>_YYYY-MM-DD_HH-MM-SS.log"
    static std::filesystem::path timestamped_path(const std::filesystem::path& directory, std::string_view prefix);

  private:
    std::filesystem::path m_path;
    std::ofstream m_file;
};

// Keeps the last `capacity` records in memory, e.g. for a UI log panel.
// snapshot() may be called from any thread.
class RingBufferSink : public Sink
{
  public:
    explicit RingBufferSink(size_t capacity = 5000);
    void write(const Record& record) override;

    std::vector<Record> snapshot() const;
    void clear();
    // Incremented on every write / clear; lets a UI skip work when nothing changed.
    uint64_t revision() const;

  private:
    mutable std::mutex m_mutex;
    std::deque<Record> m_records;
    size_t m_capacity;
    uint64_t m_revision = 0;
};

} // namespace mesh_tools::logging

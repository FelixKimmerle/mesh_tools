#include "sinks.hpp"

#include <cstdio>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <io.h>
#include <windows.h>
#else
#include <unistd.h>
#endif

namespace mesh_tools::logging
{

namespace
{

namespace ansi
{
constexpr const char* reset = "\x1b[0m";
constexpr const char* dim = "\x1b[90m";
constexpr const char* cyan = "\x1b[36m";
constexpr const char* yellow = "\x1b[33m";
constexpr const char* magenta = "\x1b[35m";
constexpr const char* green = "\x1b[32m";
constexpr const char* bold_red = "\x1b[1;31m";
} // namespace ansi

const char* level_color(Level level)
{
    switch (level)
    {
    case Level::Debug:
        return ansi::dim;
    case Level::Info:
        return ansi::green;
    case Level::Warning:
        return ansi::yellow;
    case Level::Error:
        return ansi::bold_red;
    }
    return ansi::reset;
}

bool stream_supports_color(std::FILE* stream)
{
#ifdef _WIN32
    if (!_isatty(_fileno(stream)))
    {
        return false;
    }
    HANDLE handle = GetStdHandle(stream == stderr ? STD_ERROR_HANDLE : STD_OUTPUT_HANDLE);
    DWORD mode = 0;
    if (handle == INVALID_HANDLE_VALUE || !GetConsoleMode(handle, &mode))
    {
        return false;
    }
    return SetConsoleMode(handle, mode | ENABLE_VIRTUAL_TERMINAL_PROCESSING) != 0;
#else
    return isatty(fileno(stream)) != 0;
#endif
}

// Time of day part of the full timestamp ("18:50:01.123").
std::string_view time_of_day(const std::string& timestamp)
{
    return std::string_view(timestamp).substr(11);
}

} // namespace

// =============================================================================
// ConsoleSink
// =============================================================================

ConsoleSink::ConsoleSink()
{
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);
#endif
    m_color_stdout = stream_supports_color(stdout);
    m_color_stderr = stream_supports_color(stderr);
}

void ConsoleSink::write(const Record& r)
{
    std::FILE* out = r.level >= Level::Warning ? stderr : stdout;
    const bool color = out == stderr ? m_color_stderr : m_color_stdout;
    const std::string stamp = format_timestamp(r.time);

    std::string line;
    if (color)
    {
        line = std::format("{}[{}{}{}] {}{:<7}{} {}{}{} {}", ansi::cyan, ansi::yellow, time_of_day(stamp), ansi::cyan,
                           level_color(r.level), level_name(r.level), ansi::reset, ansi::magenta, r.channel,
                           ansi::reset, r.message);
        if (r.level >= Level::Warning)
        {
            line += std::format(" {}({}:{}){}", ansi::dim, short_file_name(r.location), r.location.line(), ansi::reset);
        }
    }
    else
    {
        line = std::format("[{}] {:<7} {} {}", time_of_day(stamp), level_name(r.level), r.channel, r.message);
        if (r.level >= Level::Warning)
        {
            line += std::format(" ({}:{})", short_file_name(r.location), r.location.line());
        }
    }
    line += '\n';
    std::fwrite(line.data(), 1, line.size(), out);
}

void ConsoleSink::flush()
{
    std::fflush(stdout);
    std::fflush(stderr);
}

// =============================================================================
// FileSink
// =============================================================================

FileSink::FileSink(const std::filesystem::path& path) : m_path(path)
{
    std::error_code ec;
    if (path.has_parent_path())
    {
        std::filesystem::create_directories(path.parent_path(), ec);
    }
    m_file.open(path, std::ios::out | std::ios::app);
}

std::filesystem::path FileSink::timestamped_path(const std::filesystem::path& directory, std::string_view prefix)
{
    std::string stamp = format_timestamp(std::chrono::system_clock::now()).substr(0, 19); // drop milliseconds
    for (char& c : stamp)
    {
        if (c == ' ')
        {
            c = '_';
        }
        else if (c == ':')
        {
            c = '-';
        }
    }
    return directory / std::format("{}_{}.log", prefix, stamp);
}

void FileSink::write(const Record& r)
{
    if (!m_file)
    {
        return;
    }
    m_file << std::format("[{}] {:<7} {} {} ({}:{} {})\n", format_timestamp(r.time), level_name(r.level), r.channel,
                          r.message, short_file_name(r.location), r.location.line(), r.location.function_name());
}

void FileSink::flush()
{
    if (m_file)
    {
        m_file.flush();
    }
}

// =============================================================================
// RingBufferSink
// =============================================================================

RingBufferSink::RingBufferSink(size_t capacity) : m_capacity(capacity == 0 ? 1 : capacity)
{
}

void RingBufferSink::write(const Record& record)
{
    std::lock_guard lock(m_mutex);
    if (m_records.size() >= m_capacity)
    {
        m_records.pop_front();
    }
    m_records.push_back(record);
    ++m_revision;
}

std::vector<Record> RingBufferSink::snapshot() const
{
    std::lock_guard lock(m_mutex);
    return std::vector<Record>(m_records.begin(), m_records.end());
}

void RingBufferSink::clear()
{
    std::lock_guard lock(m_mutex);
    m_records.clear();
    ++m_revision;
}

uint64_t RingBufferSink::revision() const
{
    std::lock_guard lock(m_mutex);
    return m_revision;
}

} // namespace mesh_tools::logging

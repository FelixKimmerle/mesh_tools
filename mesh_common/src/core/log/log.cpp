#include "log.hpp"

#include "sinks.hpp"

#include <atomic>
#include <ctime>
#include <filesystem>
#include <mutex>
#include <vector>

namespace mesh_tools::logging
{

std::string_view level_name(Level level)
{
    switch (level)
    {
    case Level::Debug:
        return "debug";
    case Level::Info:
        return "info";
    case Level::Warning:
        return "warning";
    case Level::Error:
        return "error";
    }
    return "?";
}

std::string format_timestamp(std::chrono::system_clock::time_point time)
{
    const std::time_t t = std::chrono::system_clock::to_time_t(time);
    std::tm tm{};
#ifdef _WIN32
    localtime_s(&tm, &t);
#else
    localtime_r(&t, &tm);
#endif
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(time.time_since_epoch()).count() % 1000;
    return std::format("{:04}-{:02}-{:02} {:02}:{:02}:{:02}.{:03}", tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
                       tm.tm_hour, tm.tm_min, tm.tm_sec, ms);
}

std::string_view short_file_name(const std::source_location& location)
{
    std::string_view path = location.file_name();
    const size_t pos = path.find_last_of("/\\");
    return pos == std::string_view::npos ? path : path.substr(pos + 1);
}

std::string relative_file_name(const std::source_location& location)
{
    const char* raw = location.file_name();
    if (!raw || raw[0] == '\0')
    {
        return {};
    }
    std::filesystem::path p(raw);
    if (p.is_absolute())
    {
        std::error_code ec;
        const std::filesystem::path cwd = std::filesystem::current_path(ec);
        if (!ec)
        {
            const std::filesystem::path rel = std::filesystem::relative(p, cwd, ec);
            if (!ec)
            {
                const std::string rel_str = rel.generic_string();
                if (!rel_str.empty() && rel_str.rfind("..", 0) != 0)
                {
                    return rel_str;
                }
            }
        }
    }
    return p.generic_string();
}

// =============================================================================
// Logger
// =============================================================================

struct Logger::Impl
{
    std::mutex mutex;
    std::vector<std::shared_ptr<Sink>> sinks;
#ifdef NDEBUG
    std::atomic<Level> min_level{Level::Info};
#else
    std::atomic<Level> min_level{Level::Debug};
#endif
};

Logger::Logger() : m_impl(std::make_unique<Impl>())
{
    m_impl->sinks.push_back(std::make_shared<ConsoleSink>());
}

Logger::~Logger() = default;

Logger& Logger::instance()
{
    static Logger logger;
    return logger;
}

void Logger::add_sink(std::shared_ptr<Sink> sink)
{
    if (!sink)
    {
        return;
    }
    std::lock_guard lock(m_impl->mutex);
    m_impl->sinks.push_back(std::move(sink));
}

void Logger::remove_sink(const std::shared_ptr<Sink>& sink)
{
    std::lock_guard lock(m_impl->mutex);
    std::erase(m_impl->sinks, sink);
}

void Logger::clear_sinks()
{
    std::lock_guard lock(m_impl->mutex);
    m_impl->sinks.clear();
}

void Logger::set_min_level(Level level)
{
    m_impl->min_level = level;
}

Level Logger::min_level() const
{
    return m_impl->min_level;
}

void Logger::write(Record record)
{
    if (record.level < m_impl->min_level)
    {
        return;
    }
    std::lock_guard lock(m_impl->mutex);
    for (const auto& sink : m_impl->sinks)
    {
        sink->write(record);
    }
    if (record.level >= Level::Error)
    {
        for (const auto& sink : m_impl->sinks)
        {
            sink->flush();
        }
    }
}

void Logger::flush()
{
    std::lock_guard lock(m_impl->mutex);
    for (const auto& sink : m_impl->sinks)
    {
        sink->flush();
    }
}

void write(Level level, std::string_view channel, std::string message, std::source_location location)
{
    Logger::instance().write({level, std::chrono::system_clock::now(), channel, std::move(message), location});
}

} // namespace mesh_tools::logging

#pragma once

// Logging front end shared by all mesh_tools components.
//
// Libraries (mesh_io, mesh_proc) only *emit* messages; the application decides
// where they go by installing sinks (terminal, file, UI, Python, ...).
// Without any configuration, messages go to the terminal (ConsoleSink).
//
//   logging::info("Loaded {} points", n);
//   logging::warning("Skipped {} unsupported cells", skipped);
//
//   constexpr logging::Channel io_log{"mesh_io"};    // tag messages per component
//   io_log.error("Failed to parse {}", path);

#include <chrono>
#include <cstdint>
#include <format>
#include <memory>
#include <source_location>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

namespace mesh_tools::logging
{

enum class Level : uint8_t
{
    Debug,
    Info,
    Warning,
    Error,
};

std::string_view level_name(Level level);

struct Record
{
    Level level = Level::Info;
    std::chrono::system_clock::time_point time;
    std::string_view channel; // component name, must have static lifetime (string literal)
    std::string message;
    std::source_location location;
};

// "2026-10-14 18:50:01.123" (local time)
std::string format_timestamp(std::chrono::system_clock::time_point time);
// File name (without directories) of a source location.
std::string_view short_file_name(const std::source_location& location);

// Receives log records. Implementations must be thread-safe w.r.t. their own
// state only: the Logger serializes calls to write().
class Sink
{
  public:
    virtual ~Sink() = default;
    virtual void write(const Record& record) = 0;
    virtual void flush()
    {
    }
};

// Process-wide dispatcher. Thread-safe.
class Logger
{
  public:
    static Logger& instance();

    void add_sink(std::shared_ptr<Sink> sink);
    void remove_sink(const std::shared_ptr<Sink>& sink);
    // Removes all sinks, including the default console sink.
    void clear_sinks();

    // Records below this level are dropped (default: Info, or Debug in debug builds).
    void set_min_level(Level level);
    Level min_level() const;

    void write(Record record);
    void flush();

  private:
    Logger();
    struct Impl;
    std::unique_ptr<Impl> m_impl;

  public:
    ~Logger();
    Logger(const Logger&) = delete;
    Logger& operator=(const Logger&) = delete;
};

// A format string that also captures the caller's source location.
template <typename... Args> struct FormatWithLocation
{
    std::format_string<Args...> fmt;
    std::source_location location;

    template <typename S>
        requires std::convertible_to<const S&, std::string_view>
    consteval FormatWithLocation(const S& s, std::source_location loc = std::source_location::current())
        : fmt(s), location(loc)
    {
    }
};

template <typename... Args> using Fmt = FormatWithLocation<std::type_identity_t<Args>...>;

// Writes an already formatted message (e.g. an exception's what()).
void write(Level level, std::string_view channel, std::string message,
           std::source_location location = std::source_location::current());

// A named component; messages carry its name (shown in all sinks, filterable in the UI).
struct Channel
{
    std::string_view name;

    template <typename... Args> void debug(Fmt<Args...> f, Args&&... args) const
    {
        emit(Level::Debug, f.location, std::format(f.fmt, std::forward<Args>(args)...));
    }
    template <typename... Args> void info(Fmt<Args...> f, Args&&... args) const
    {
        emit(Level::Info, f.location, std::format(f.fmt, std::forward<Args>(args)...));
    }
    template <typename... Args> void warning(Fmt<Args...> f, Args&&... args) const
    {
        emit(Level::Warning, f.location, std::format(f.fmt, std::forward<Args>(args)...));
    }
    template <typename... Args> void error(Fmt<Args...> f, Args&&... args) const
    {
        emit(Level::Error, f.location, std::format(f.fmt, std::forward<Args>(args)...));
    }

  private:
    void emit(Level level, const std::source_location& location, std::string message) const
    {
        write(level, name, std::move(message), location);
    }
};

// Default channel for application code.
inline constexpr Channel app{"app"};

template <typename... Args> void debug(Fmt<Args...> f, Args&&... args)
{
    write(Level::Debug, app.name, std::format(f.fmt, std::forward<Args>(args)...), f.location);
}
template <typename... Args> void info(Fmt<Args...> f, Args&&... args)
{
    write(Level::Info, app.name, std::format(f.fmt, std::forward<Args>(args)...), f.location);
}
template <typename... Args> void warning(Fmt<Args...> f, Args&&... args)
{
    write(Level::Warning, app.name, std::format(f.fmt, std::forward<Args>(args)...), f.location);
}
template <typename... Args> void error(Fmt<Args...> f, Args&&... args)
{
    write(Level::Error, app.name, std::format(f.fmt, std::forward<Args>(args)...), f.location);
}

} // namespace mesh_tools::logging

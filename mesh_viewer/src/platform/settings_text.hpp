#pragma once

#include <algorithm>
#include <charconv>
#include <cmath>
#include <filesystem>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

namespace mesh_tools::viewer
{

// Settings as a small text file of `name=value` lines. A function lists every setting once,
//     template <typename Io> void visit(Io& io, Settings& s) { io("size", s.size, 0.1f, 5.0f); ... }
// and SettingsWriter or SettingsReader as `io` writes or reads them: numbers with their limits, bools,
// strings, and enums with their last value. Unknown names are ignored, missing ones keep their value.
class SettingsWriter
{
  public:
    explicit SettingsWriter(std::string_view title);
    const std::string& text() const
    {
        return m_text;
    }

    void operator()(std::string_view name, const float& v, float, float);
    void operator()(std::string_view name, const int& v, int, int);
    void operator()(std::string_view name, const bool& v);
    void operator()(std::string_view name, const std::string& v);
    template <typename E>
        requires std::is_enum_v<E>
    void operator()(std::string_view name, const E& v, E last)
    {
        (*this)(name, static_cast<int>(v), 0, static_cast<int>(last));
    }

  private:
    void line(std::string_view name, std::string_view value);
    std::string m_text;
};

class SettingsReader
{
  public:
    explicit SettingsReader(std::string text) : m_text(std::move(text))
    {
    }

    template <typename T>
        requires std::is_arithmetic_v<T>
    void operator()(std::string_view name, T& v, T lo, T hi)
    {
        if (number(name, v))
        {
            v = std::clamp(v, lo, hi);
        }
    }
    void operator()(std::string_view name, bool& v)
    {
        if (int i = 0; number(name, i))
        {
            v = i != 0;
        }
    }
    void operator()(std::string_view name, std::string& v)
    {
        if (const std::string* s = find(name))
        {
            v = *s;
        }
    }
    template <typename E>
        requires std::is_enum_v<E>
    void operator()(std::string_view name, E& v, E last)
    {
        if (int i = 0; number(name, i))
        {
            v = static_cast<E>(std::clamp(i, 0, static_cast<int>(last)));
        }
    }

  private:
    // The value of the last line `name=...`, if any.
    const std::string* find(std::string_view name);
    // (std::from_chars: the same in every locale)
    template <typename T> bool number(std::string_view name, T& out)
    {
        const std::string* v = find(name);
        T parsed{};
        if (!v || std::from_chars(v->data(), v->data() + v->size(), parsed).ec != std::errc{})
        {
            return false;
        }
        if constexpr (std::is_floating_point_v<T>)
        {
            if (!std::isfinite(parsed))
            {
                return false;
            }
        }
        out = parsed;
        return true;
    }

    std::string m_text;
    std::string m_value;
};

// The whole file; empty if there is none.
std::string read_settings_file(const std::filesystem::path& path);
// Creates the directory if needed.
void write_settings_file(const std::filesystem::path& path, const std::string& text);

} // namespace mesh_tools::viewer

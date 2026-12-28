#include "settings_text.hpp"

#include <format>
#include <fstream>
#include <iterator>
#include <sstream>
#include <system_error>

namespace mesh_tools::viewer
{

SettingsWriter::SettingsWriter(std::string_view title) : m_text(std::format("# {}\n", title))
{
}

void SettingsWriter::line(std::string_view name, std::string_view value)
{
    m_text += std::format("{}={}\n", name, value);
}

void SettingsWriter::operator()(std::string_view name, const float& v, float, float)
{
    line(name, std::format("{}", v));
}

void SettingsWriter::operator()(std::string_view name, const int& v, int, int)
{
    line(name, std::format("{}", v));
}

void SettingsWriter::operator()(std::string_view name, const bool& v)
{
    line(name, v ? "1" : "0");
}

void SettingsWriter::operator()(std::string_view name, const std::string& v)
{
    std::string one_line = v;
    std::replace_if(one_line.begin(), one_line.end(), [](char c) { return c == '\n' || c == '\r'; }, ' ');
    line(name, one_line);
}

const std::string* SettingsReader::find(std::string_view name)
{
    std::istringstream in(m_text);
    bool found = false;
    for (std::string l; std::getline(in, l);)
    {
        if (l.size() > name.size() && l[name.size()] == '=' && l.starts_with(name))
        {
            m_value = l.substr(name.size() + 1);
            if (!m_value.empty() && m_value.back() == '\r')
            {
                m_value.pop_back();
            }
            found = true;
        }
    }
    return found ? &m_value : nullptr;
}

std::string read_settings_file(const std::filesystem::path& path)
{
    std::ifstream in(path, std::ios::binary);
    return in ? std::string{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()} : std::string{};
}

void write_settings_file(const std::filesystem::path& path, const std::string& text)
{
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);
    std::ofstream(path, std::ios::binary) << text;
}

} // namespace mesh_tools::viewer

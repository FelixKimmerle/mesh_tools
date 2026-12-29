#include "mesh_folder.hpp"

#include "job_progress.hpp"
#include "mesh_loader.hpp"
#include "platform/paths.hpp"

#include <algorithm>
#include <cctype>
#include <exception>
#include <format>
#include <system_error>
#include <tuple>
#include <utility>

namespace mesh_tools::viewer
{

namespace fs = std::filesystem;

namespace
{

std::string lower_case(std::string text)
{
    std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return char(std::tolower(c)); });
    return text;
}

} // namespace

fs::path full_path(const fs::path& path)
{
    std::error_code ec;
    const fs::path absolute = fs::absolute(path, ec);
    const fs::path out = (ec ? path : absolute).lexically_normal();
    return out.has_filename() || !out.has_relative_path() ? out : out.parent_path(); // (without a "/" at the end)
}

MeshFolder::Contents MeshFolder::read(const fs::path& folder)
{
    Contents out{.path = folder, .entries = {}, .problem = {}};
    try
    {
        const std::vector<std::string> extensions = readable_extensions();
        for (const fs::directory_entry& found : fs::directory_iterator(folder))
        {
            Entry entry{.name = to_utf8(found.path().filename()), .path = found.path()};
            if (entry.name.starts_with('.'))
            {
                continue;
            }
            std::error_code ec; // (e.g. a link to nowhere: neither a folder nor a file)
            entry.folder = found.is_directory(ec);
            if (!entry.folder)
            {
                std::string extension = lower_case(to_utf8(entry.path.extension()));
                extension.erase(0, 1);
                if (!found.is_regular_file(ec) || !std::binary_search(extensions.begin(), extensions.end(), extension))
                {
                    continue;
                }
                const uintmax_t size = found.file_size(ec);
                entry.size = ec ? 0 : size;
            }
            out.entries.push_back(std::move(entry));
        }
    }
    catch (const fs::filesystem_error& e)
    {
        out.problem = std::format("This folder cannot be read: {}", e.code().message());
    }
    catch (const std::exception& e)
    {
        out.problem = std::format("This folder cannot be read: {}", e.what());
    }
    std::sort(out.entries.begin(), out.entries.end(), [](const Entry& a, const Entry& b) {
        const std::string low_a = lower_case(a.name), low_b = lower_case(b.name);
        return std::tie(b.folder, low_a, a.name) < std::tie(a.folder, low_b, b.name);
    });
    return out;
}

void MeshFolder::open(const fs::path& folder)
{
    m_wanted = full_path(folder);
    update();
}

void MeshFolder::update()
{
    const auto now = std::chrono::steady_clock::now();
    if (is_ready(m_job))
    {
        Contents contents = m_job.get();
        if (contents.path == m_wanted) // (else they have gone on meanwhile)
        {
            m_shown = std::move(contents);
            m_read_at = now;
        }
    }
    if (!m_job.valid() && !m_wanted.empty() && (reading() || now - m_read_at > m_read_again_after))
    {
        m_job = std::async(std::launch::async, read, m_wanted);
    }
}

} // namespace mesh_tools::viewer

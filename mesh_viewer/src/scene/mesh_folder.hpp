#pragma once

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <future>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

// The meshes in a folder and the folders in it, to choose one from. Read in the background: a disk that has to wake
// up must not stop the pictures of a headset.
class MeshFolder
{
  public:
    struct Entry
    {
        std::string name; // UTF-8
        std::filesystem::path path;
        bool folder = false;
        uint64_t size = 0; // bytes
    };

    // `read_again_after`: files come and go.
    explicit MeshFolder(std::chrono::milliseconds read_again_after = std::chrono::seconds(3))
        : m_read_again_after(read_again_after)
    {
    }

    // Shows this folder once it has been read, see update().
    void open(const std::filesystem::path& folder);
    // Once per picture while somebody looks at it.
    void update();

    // What is shown, an absolute path. Empty: nothing yet.
    const std::filesystem::path& path() const
    {
        return m_shown.path;
    }
    // Folders first, by name. Hidden ones are left out.
    const std::vector<Entry>& entries() const
    {
        return m_shown.entries;
    }
    // Why it cannot be read.
    const std::string& problem() const
    {
        return m_shown.problem;
    }
    // Another one is on its way.
    bool reading() const
    {
        return m_wanted != m_shown.path;
    }

  private:
    struct Contents
    {
        std::filesystem::path path;
        std::vector<Entry> entries;
        std::string problem;
    };
    static Contents read(const std::filesystem::path& folder);

    std::chrono::milliseconds m_read_again_after;
    std::filesystem::path m_wanted;
    Contents m_shown;
    std::future<Contents> m_job;
    std::chrono::steady_clock::time_point m_read_at{};
};

// Absolute and without "..": the same file always has the same path.
std::filesystem::path full_path(const std::filesystem::path& path);

} // namespace mesh_tools::viewer

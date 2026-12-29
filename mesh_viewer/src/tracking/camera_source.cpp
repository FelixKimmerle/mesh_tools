#include "camera_source.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <utility>

namespace mesh_tools::viewer::tracking
{

// The cameras of the platform: camera_v4l2.cpp or camera_sdl.cpp.
std::unique_ptr<CameraSource> open_platform_camera(const CameraConfig& config);

namespace
{

// Images from files at a fixed rate, over and over: recordings for tests and for trying settings
// without sitting in front of the camera.
class Recording final : public CameraSource
{
  public:
    Recording(const std::filesystem::path& path, const CameraConfig& config) : m_fps(std::max(config.fps, 1))
    {
        namespace fs = std::filesystem;
        std::vector<fs::path> files;
        if (fs::is_directory(path))
        {
            for (const auto& entry : fs::directory_iterator(path))
            {
                std::string extension = entry.path().extension().string();
                std::transform(extension.begin(), extension.end(), extension.begin(),
                               [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                if (extension == ".jpg" || extension == ".jpeg" || extension == ".png")
                {
                    files.push_back(entry.path());
                }
            }
            std::sort(files.begin(), files.end());
        }
        else
        {
            files.push_back(path);
        }
        for (const fs::path& file : files)
        {
            std::ifstream in(file, std::ios::binary);
            std::vector<uint8_t> data{std::istreambuf_iterator<char>(in), {}};
            split(std::move(data));
        }
        if (m_images.empty())
        {
            throw std::runtime_error(std::format("no JPEG or PNG images in '{}'", path.string()));
        }
        m_name = std::format("recording {} ({} images, {} Hz)", path.filename().string(), m_images.size(), m_fps);
        m_start = steady_seconds();
    }

    bool read(Image& out, double& time) override
    {
        const auto due = [&] { return m_start + double(m_next) / m_fps; };
        // (like a camera: images nobody fetched in time are gone)
        const size_t wanted = m_next;
        m_next = std::max(m_next, static_cast<size_t>(std::max(0.0, (steady_seconds() - m_start) * m_fps - 1.0)));
        m_missed += static_cast<int>(m_next - wanted);
        const double wait = due() - steady_seconds();
        if (wait > 0.0)
        {
            std::this_thread::sleep_for(std::chrono::duration<double>(std::min(wait, 0.2)));
            if (wait > 0.2)
            {
                return false;
            }
        }
        time = due();
        m_skipped = std::exchange(m_missed, 0);
        return decode_image(m_images[m_next++ % m_images.size()], out);
    }

    int skipped() const override
    {
        return m_skipped;
    }

    std::string description() const override
    {
        return m_name;
    }

  private:
    // One image, or many JPEGs in a row.
    void split(std::vector<uint8_t> data)
    {
        const auto is_start = [&](size_t i) {
            return i + 2 < data.size() && data[i] == 0xff && data[i + 1] == 0xd8 && data[i + 2] == 0xff;
        };
        if (!is_start(0))
        {
            m_images.push_back(std::move(data));
            return;
        }
        size_t begin = 0;
        for (size_t i = 2; i + 1 < data.size(); ++i)
        {
            // end of image, followed by the next one or the end of the file (not a thumbnail's end)
            if (data[i] == 0xff && data[i + 1] == 0xd9 && (i + 2 >= data.size() || is_start(i + 2)))
            {
                m_images.emplace_back(data.begin() + std::ptrdiff_t(begin), data.begin() + std::ptrdiff_t(i + 2));
                begin = i + 2;
                ++i;
            }
        }
        if (m_images.empty())
        {
            m_images.push_back(std::move(data));
        }
    }

    std::vector<std::vector<uint8_t>> m_images;
    std::string m_name;
    double m_fps = 30.0;
    double m_start = 0.0;
    size_t m_next = 0;
    int m_missed = 0; // since the last image
    int m_skipped = 0;
};

// Turns the images of a camera mounted sideways.
class Turned final : public CameraSource
{
  public:
    Turned(std::unique_ptr<CameraSource> camera, int quarter_turns)
        : m_camera(std::move(camera)), m_quarter_turns(quarter_turns)
    {
    }
    bool read(Image& out, double& time) override
    {
        if (!m_camera->read(m_image, time))
        {
            return false;
        }
        rotate_image(m_image, m_quarter_turns, out);
        return true;
    }
    int skipped() const override
    {
        return m_camera->skipped();
    }
    std::string description() const override
    {
        return std::format("{}, turned by {}°", m_camera->description(), m_quarter_turns * 90);
    }

  private:
    std::unique_ptr<CameraSource> m_camera;
    int m_quarter_turns;
    Image m_image;
};

bool is_recording(const std::string& source)
{
    std::error_code ec;
    return !source.empty() && !source.starts_with("/dev/") &&
           (std::filesystem::is_directory(source, ec) || std::filesystem::is_regular_file(source, ec));
}

} // namespace

double steady_seconds()
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::unique_ptr<CameraSource> open_camera(const CameraConfig& config)
{
    std::unique_ptr<CameraSource> camera =
        is_recording(config.source) ? std::make_unique<Recording>(config.source, config) : open_platform_camera(config);
    const int turns = ((config.quarter_turns % 4) + 4) % 4;
    if (turns != 0)
    {
        camera = std::make_unique<Turned>(std::move(camera), turns);
    }
    return camera;
}

} // namespace mesh_tools::viewer::tracking

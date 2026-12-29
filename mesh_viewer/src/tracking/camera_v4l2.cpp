// Cameras on Linux, straight from the kernel. (SDL's camera API does not offer the compressed
// formats, without which USB cameras only reach a few images per second above 640 x 480.)
#ifdef __linux__

#include "camera_source.hpp"

#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <filesystem>
#include <format>
#include <optional>
#include <span>
#include <stdexcept>
#include <system_error>

namespace mesh_tools::viewer::tracking
{

namespace
{

int control(int fd, unsigned long request, void* argument)
{
    int result = 0;
    do
    {
        result = ioctl(fd, request, argument);
    } while (result < 0 && errno == EINTR);
    return result;
}

std::string error_text()
{
    return std::generic_category().message(errno);
}

struct File
{
    explicit File(const std::string& path) : fd(open(path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC))
    {
    }
    ~File()
    {
        if (fd >= 0)
        {
            close(fd);
        }
    }
    File(const File&) = delete;
    File& operator=(const File&) = delete;
    int fd;
};

bool has_format(int fd, uint32_t format)
{
    v4l2_fmtdesc f{};
    f.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    for (; control(fd, VIDIOC_ENUM_FMT, &f) == 0; ++f.index)
    {
        if (f.pixelformat == format)
        {
            return true;
        }
    }
    return false;
}

// The camera's name if the device delivers images we can read (webcams also have metadata devices).
std::optional<std::string> camera_name(int fd)
{
    v4l2_capability cap{};
    if (control(fd, VIDIOC_QUERYCAP, &cap) < 0)
    {
        return std::nullopt;
    }
    const uint32_t caps = cap.capabilities & V4L2_CAP_DEVICE_CAPS ? cap.device_caps : cap.capabilities;
    if (!(caps & V4L2_CAP_VIDEO_CAPTURE) || !(caps & V4L2_CAP_STREAMING) ||
        !(has_format(fd, V4L2_PIX_FMT_MJPEG) || has_format(fd, V4L2_PIX_FMT_YUYV)))
    {
        return std::nullopt;
    }
    std::string name(reinterpret_cast<const char*>(cap.card));
    while (!name.empty() && name.back() == ' ')
    {
        name.pop_back();
    }
    // many say it twice: "Name : Name"
    const size_t colon = name.find(": ");
    if (colon != std::string::npos &&
        name.substr(colon + 2).starts_with(name.substr(0, name.find_last_not_of(' ', colon - 1) + 1)))
    {
        name = name.substr(colon + 2);
    }
    return name;
}

void yuyv_to_rgb(std::span<const uint8_t> data, int stride, Image& out)
{
    const auto clamp8 = [](int v) { return static_cast<uint8_t>(std::clamp(v, 0, 255)); };
    for (int y = 0; y < out.height; ++y)
    {
        const uint8_t* s = data.data() + static_cast<size_t>(y) * static_cast<size_t>(stride);
        uint8_t* d = out.pixel(0, y);
        for (int x = 0; x + 1 < out.width; x += 2, s += 4, d += 6)
        {
            const int u = s[1] - 128, v = s[3] - 128; // BT.601, limited range, 8 bit fixed point
            const int r = 409 * v + 128, g = -100 * u - 208 * v + 128, b = 516 * u + 128;
            for (int k = 0; k < 2; ++k)
            {
                const int l = 298 * (s[2 * k] - 16);
                d[3 * k] = clamp8((l + r) >> 8);
                d[3 * k + 1] = clamp8((l + g) >> 8);
                d[3 * k + 2] = clamp8((l + b) >> 8);
            }
        }
    }
}

class V4l2Camera final : public CameraSource
{
  public:
    V4l2Camera(const std::string& path, const CameraConfig& config) : m_file(path)
    {
        const int fd = m_file.fd;
        if (fd < 0)
        {
            throw std::runtime_error(
                errno == EACCES ? std::format("no permission to use {} (is your user in the 'video' group?)", path)
                                : std::format("cannot open {}: {}", path, error_text()));
        }
        const auto name = camera_name(fd);
        if (!name)
        {
            throw std::runtime_error(std::format("{} is not a camera with MJPG or YUYV images", path));
        }
        v4l2_format format{};
        format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        format.fmt.pix.width = static_cast<uint32_t>(config.width);
        format.fmt.pix.height = static_cast<uint32_t>(config.height);
        format.fmt.pix.pixelformat = has_format(fd, V4L2_PIX_FMT_MJPEG) ? V4L2_PIX_FMT_MJPEG : V4L2_PIX_FMT_YUYV;
        format.fmt.pix.field = V4L2_FIELD_ANY;
        if (control(fd, VIDIOC_S_FMT, &format) < 0)
        {
            throw std::runtime_error(errno == EBUSY ? std::format("{} is used by another program", *name)
                                                    : std::format("{}: {}", *name, error_text()));
        }
        m_format = format.fmt.pix;
        if (m_format.pixelformat != V4L2_PIX_FMT_MJPEG && m_format.pixelformat != V4L2_PIX_FMT_YUYV)
        {
            throw std::runtime_error(std::format("{} does not deliver MJPG or YUYV images", *name));
        }
        v4l2_streamparm rate{};
        rate.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        rate.parm.capture.timeperframe = {1, static_cast<uint32_t>(std::max(config.fps, 1))};
        double hz = config.fps;
        if (control(fd, VIDIOC_S_PARM, &rate) == 0 && rate.parm.capture.timeperframe.numerator > 0)
        {
            hz = double(rate.parm.capture.timeperframe.denominator) / rate.parm.capture.timeperframe.numerator;
        }
        if (config.hold_frame_rate)
        {
            v4l2_control exposure{V4L2_CID_EXPOSURE_AUTO_PRIORITY, 0};
            if (control(fd, VIDIOC_G_CTRL, &exposure) == 0 && exposure.value != 0)
            {
                m_restore_exposure = exposure;
                exposure.value = 0;
                control(fd, VIDIOC_S_CTRL, &exposure);
            }
        }
        m_name = std::format("{}, {}x{} {}, {:.0f} Hz", *name, m_format.width, m_format.height,
                             m_format.pixelformat == V4L2_PIX_FMT_MJPEG ? "MJPG" : "YUYV", hz);
        try
        {
            start(*name);
        }
        catch (...)
        {
            stop();
            throw;
        }
    }
    ~V4l2Camera() override
    {
        stop();
    }

    bool read(Image& out, double& time) override
    {
        const int fd = m_file.fd;
        pollfd p{fd, POLLIN, 0};
        const int ready = poll(&p, 1, 200);
        if (ready <= 0)
        {
            return false;
        }
        // The newest image that is there; older ones go straight back.
        std::optional<v4l2_buffer> newest;
        while (true)
        {
            v4l2_buffer b{};
            b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            b.memory = V4L2_MEMORY_MMAP;
            if (control(fd, VIDIOC_DQBUF, &b) < 0)
            {
                if (errno == EAGAIN)
                {
                    break;
                }
                throw std::runtime_error(std::format("the camera stopped: {}", error_text()));
            }
            if (newest)
            {
                control(fd, VIDIOC_QBUF, &*newest);
            }
            newest = b;
        }
        if (!newest)
        {
            if (p.revents & (POLLERR | POLLHUP | POLLNVAL))
            {
                throw std::runtime_error("the camera stopped");
            }
            return false;
        }
        bool ok = false;
        if (!(newest->flags & V4L2_BUF_FLAG_ERROR) && newest->index < m_buffers.size())
        {
            const std::span data = std::span(m_buffers[newest->index])
                                       .first(std::min<size_t>(newest->bytesused, m_buffers[newest->index].size()));
            if (m_format.pixelformat == V4L2_PIX_FMT_MJPEG)
            {
                ok = decode_image(data, out);
            }
            else if (data.size() >= size_t(m_format.bytesperline) * m_format.height)
            {
                out.resize(static_cast<int>(m_format.width), static_cast<int>(m_format.height));
                yuyv_to_rgb(data, static_cast<int>(m_format.bytesperline), out);
                ok = true;
            }
            // (the driver's time stamps are CLOCK_MONOTONIC, which is std::chrono::steady_clock)
            const bool monotonic = (newest->flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
            const double now = steady_seconds();
            time = monotonic ? double(newest->timestamp.tv_sec) + 1e-6 * double(newest->timestamp.tv_usec) : now;
            if (time > now || time < now - 1.0)
            {
                time = now;
            }
            // (the driver counts all images; the count begins again with the stream)
            const uint32_t passed = newest->sequence - m_sequence;
            m_skipped = ok && passed > 0 && passed < 100 ? static_cast<int>(passed) - 1 : 0;
            m_sequence = ok ? newest->sequence : m_sequence;
        }
        control(fd, VIDIOC_QBUF, &*newest);
        return ok;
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
    void start(const std::string& name)
    {
        const int fd = m_file.fd;
        v4l2_requestbuffers request{};
        request.count = 4;
        request.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        request.memory = V4L2_MEMORY_MMAP;
        if (control(fd, VIDIOC_REQBUFS, &request) < 0)
        {
            throw std::runtime_error(errno == EBUSY ? std::format("{} is used by another program", name)
                                                    : std::format("{}: {}", name, error_text()));
        }
        for (uint32_t i = 0; i < request.count; ++i)
        {
            v4l2_buffer b{};
            b.index = i;
            b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            b.memory = V4L2_MEMORY_MMAP;
            void* memory = MAP_FAILED;
            if (control(fd, VIDIOC_QUERYBUF, &b) == 0)
            {
                memory = mmap(nullptr, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
            }
            if (memory == MAP_FAILED)
            {
                throw std::runtime_error(std::format("{}: {}", name, error_text()));
            }
            m_buffers.emplace_back(static_cast<const uint8_t*>(memory), b.length);
            control(fd, VIDIOC_QBUF, &b);
        }
        int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (control(fd, VIDIOC_STREAMON, &type) < 0)
        {
            throw std::runtime_error(std::format(
                "{}: {}", name, errno == ENOSPC ? "not enough USB bandwidth, choose a smaller image" : error_text()));
        }
    }
    void stop()
    {
        int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        control(m_file.fd, VIDIOC_STREAMOFF, &type);
        for (const std::span<const uint8_t> b : m_buffers)
        {
            munmap(const_cast<uint8_t*>(b.data()), b.size());
        }
        m_buffers.clear();
        if (m_restore_exposure)
        {
            control(m_file.fd, VIDIOC_S_CTRL, &*m_restore_exposure);
            m_restore_exposure.reset();
        }
    }

    File m_file;
    v4l2_pix_format m_format{};
    std::vector<std::span<const uint8_t>> m_buffers;
    std::optional<v4l2_control> m_restore_exposure;
    uint32_t m_sequence = 0; // of the last image
    int m_skipped = 0;
    std::string m_name;
};

} // namespace

std::vector<CameraInfo> list_cameras()
{
    std::vector<CameraInfo> out;
    for (int i = 0; i < 64; ++i)
    {
        const std::string path = std::format("/dev/video{}", i);
        std::error_code ec;
        if (!std::filesystem::exists(path, ec))
        {
            continue;
        }
        const File file(path);
        if (file.fd < 0)
        {
            continue;
        }
        if (const auto name = camera_name(file.fd))
        {
            out.push_back({path, *name});
        }
    }
    return out;
}

std::unique_ptr<CameraSource> open_platform_camera(const CameraConfig& config)
{
    std::string path = config.source;
    if (path.empty())
    {
        const auto cameras = list_cameras();
        if (cameras.empty())
        {
            throw std::runtime_error("no camera found");
        }
        path = cameras.front().id;
    }
    return std::make_unique<V4l2Camera>(path, config);
}

void init_cameras()
{
}

} // namespace mesh_tools::viewer::tracking

#endif

#include "gpu_load.hpp"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <system_error>
#include <utility>

namespace mesh_tools::viewer
{

namespace
{

namespace fs = std::filesystem;
using Clients = std::map<std::string, GpuClient>;

std::string read_text(const fs::path& path)
{
    std::ifstream in(path);
    return {std::istreambuf_iterator<char>(in), {}};
}

template <typename Function> void for_each_entry(const fs::path& folder, Function&& function)
{
    std::error_code error; // (processes come and go, and some are not ours)
    for (fs::directory_iterator it(folder, error), end; !error && it != end; it.increment(error))
    {
        function(it->path());
    }
}

std::vector<fs::path> processes(const std::vector<std::string>& names)
{
    std::vector<fs::path> out;
    for_each_entry("/proc", [&](const fs::path& p) {
        const std::string number = p.filename().string();
        if (number.find_first_not_of("0123456789") != std::string::npos)
        {
            return;
        }
        std::string name = read_text(p / "comm");
        name = name.substr(0, name.find('\n'));
        if (std::find(names.begin(), names.end(), name) != names.end())
        {
            out.push_back(p);
        }
    });
    return out;
}

Clients clients_of(const std::vector<fs::path>& processes)
{
    Clients out;
    for (const fs::path& process : processes)
    {
        for_each_entry(process / "fdinfo", [&](const fs::path& file) {
            GpuClient client = parse_gpu_client(read_text(file));
            if (!client.id.empty())
            {
                out[client.id] = std::move(client);
            }
        });
    }
    return out;
}

} // namespace

GpuClient parse_gpu_client(const std::string& text)
{
    GpuClient out;
    std::istringstream in(text);
    for (std::string line; std::getline(in, line);)
    {
        const size_t colon = line.find(':');
        if (colon == std::string::npos || !line.starts_with("drm-"))
        {
            continue;
        }
        const std::string name = line.substr(0, colon);
        std::istringstream value(line.substr(colon + 1));
        if (name == "drm-client-id" || name == "drm-pdev") // (each card counts its own clients)
        {
            std::string part;
            value >> part;
            out.id += part + ' ';
        }
        else if (name.starts_with("drm-engine-") && !name.starts_with("drm-engine-capacity-"))
        {
            uint64_t ns = 0;
            value >> ns;
            const std::string engine = name.substr(std::string("drm-engine-").size());
            const bool video = engine.starts_with("enc") || engine.starts_with("dec") || engine.starts_with("video") ||
                               engine.starts_with("jpeg");
            (video ? out.video_ns : out.drawing_ns) += ns;
        }
    }
    return out;
}

GpuLoadOfOthers::GpuLoadOfOthers(std::vector<std::string> programs) : m_programs(std::move(programs))
{
#ifdef __linux__
    m_thread = std::thread([this] { watch(); });
#endif
}

GpuLoadOfOthers::~GpuLoadOfOthers()
{
    {
        const std::lock_guard lock(m_mutex);
        m_stop = true;
    }
    m_wake.notify_all();
    if (m_thread.joinable())
    {
        m_thread.join();
    }
}

GpuLoad GpuLoadOfOthers::load() const
{
    const std::lock_guard lock(m_mutex);
    return m_load;
}

void GpuLoadOfOthers::watch()
{
    using Clock = std::chrono::steady_clock;
    Clients before;
    Clock::time_point then = Clock::now();
    std::unique_lock lock(m_mutex);
    while (!m_stop)
    {
        lock.unlock();
        Clients now = clients_of(processes(m_programs));
        const Clock::time_point time = Clock::now();
        const double seconds = std::max(1e-3, std::chrono::duration<double>(time - std::exchange(then, time)).count());
        GpuLoad load;
        for (const auto& [id, client] : now)
        {
            const auto old = before.find(id);
            if (old == before.end())
            {
                continue;
            }
            const auto spent = [&](uint64_t GpuClient::* ns) {
                return client.*ns > old->second.*ns ? 1e-6 * double(client.*ns - old->second.*ns) / seconds : 0.0;
            };
            load.drawing += spent(&GpuClient::drawing_ns);
            load.video += spent(&GpuClient::video_ns);
        }
        before = std::move(now);
        lock.lock();
        m_load = load;
        m_wake.wait_for(lock, std::chrono::milliseconds(500), [this] { return m_stop; });
    }
}

} // namespace mesh_tools::viewer

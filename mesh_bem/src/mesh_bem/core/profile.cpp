#include "profile.hpp"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <map>
#include <mutex>
#include <sstream>
#include <thread>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
// (after windows.h) PSAPI_VERSION 2 (the default since Windows 7): K32GetProcessMemoryInfo from kernel32
#include <psapi.h>
#endif

namespace mesh_tools::bem::profile
{

namespace
{
std::mutex mutex;
std::vector<Section> all_sections; // in order of first appearance
std::map<std::string, size_t> index_of;
std::vector<MemoryRecord> all_memory;
thread_local std::vector<std::string> stack;

// A sampler thread reads the RSS every few milliseconds and raises the peak of every running
// section, so short memory spikes (temporary copies) are attributed to the step causing them.
struct Sampler
{
    std::mutex lock;
    std::vector<double> peak; // per slot
    std::vector<char> active;
    std::thread worker;
    std::atomic<bool> running{false};
    std::atomic<int> users{0};

    int open(double rss)
    {
        std::lock_guard g(lock);
        int slot = -1;
        for (size_t i = 0; i < active.size(); ++i)
        {
            if (!active[i])
            {
                slot = int(i);
                break;
            }
        }
        if (slot < 0)
        {
            slot = int(active.size());
            active.push_back(0);
            peak.push_back(0);
        }
        active[slot] = 1;
        peak[slot] = rss;
        if (!running.exchange(true))
        {
            worker = std::thread([this] {
                while (running)
                {
                    const double rss_now = current_rss_mb();
                    {
                        std::lock_guard g2(lock);
                        for (size_t i = 0; i < active.size(); ++i)
                        {
                            if (active[i] && rss_now > peak[i])
                            {
                                peak[i] = rss_now;
                            }
                        }
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
                }
            });
            worker.detach();
        }
        return slot;
    }
    double close(int slot, double rss)
    {
        std::lock_guard g(lock);
        active[slot] = 0;
        return std::max(peak[slot], rss);
    }
};
Sampler& sampler()
{
    static Sampler* s = new Sampler(); // never destroyed: the detached thread keeps using it
    return *s;
}

double now_seconds()
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

[[maybe_unused]] double status_field_mb(const char* key)
{
    std::ifstream f("/proc/self/status");
    std::string line;
    while (std::getline(f, line))
    {
        if (line.rfind(key, 0) == 0)
        {
            std::istringstream is(line.substr(std::string(key).size()));
            double kb = 0;
            is >> kb;
            return kb / 1024.0;
        }
    }
    return 0.0;
}
} // namespace

#ifdef _WIN32
// The working set: the Windows counterpart of the resident set size.
double current_rss_mb()
{
    PROCESS_MEMORY_COUNTERS pmc{};
    return K32GetProcessMemoryInfo(GetCurrentProcess(), &pmc, sizeof(pmc)) ? double(pmc.WorkingSetSize) / 1048576.0
                                                                           : 0.0;
}

double peak_rss_mb()
{
    PROCESS_MEMORY_COUNTERS pmc{};
    return K32GetProcessMemoryInfo(GetCurrentProcess(), &pmc, sizeof(pmc))
               ? double(pmc.PeakWorkingSetSize) / 1048576.0
               : 0.0;
}
#else
double current_rss_mb()
{
    return status_field_mb("VmRSS:");
}

double peak_rss_mb()
{
    return status_field_mb("VmHWM:");
}
#endif

Scope::Scope(std::string name) : start_seconds_(now_seconds()), start_rss_mb_(current_rss_mb())
{
    slot_ = sampler().open(start_rss_mb_);
    path_ = stack.empty() ? name : stack.back() + "/" + name;
    stack.push_back(path_);
}

Scope::~Scope()
{
    const double elapsed = now_seconds() - start_seconds_;
    const double rss = current_rss_mb();
    const double peak = sampler().close(slot_, rss);
    stack.pop_back();
    std::lock_guard lock(mutex);
    auto it = index_of.find(path_);
    if (it == index_of.end())
    {
        it = index_of.emplace(path_, all_sections.size()).first;
        all_sections.push_back({path_});
    }
    Section& s = all_sections[it->second];
    s.seconds += elapsed;
    s.calls += 1;
    s.rss_mb_after = rss;
    s.rss_growth_mb += rss - start_rss_mb_;
    s.rss_peak_mb = std::max(s.rss_peak_mb, peak);
}

void record_memory(const std::string& name, std::size_t bytes)
{
    std::lock_guard lock(mutex);
    const std::string path = stack.empty() ? name : stack.back() + "/" + name;
    all_memory.push_back({path, double(bytes) / (1024.0 * 1024.0)});
}

std::vector<Section> sections()
{
    std::lock_guard lock(mutex);
    return all_sections;
}

std::vector<MemoryRecord> memory_records()
{
    std::lock_guard lock(mutex);
    return all_memory;
}

std::string report()
{
    std::lock_guard lock(mutex);
    std::ostringstream os;
    char line[512];
    std::snprintf(line, sizeof line, "%-58s %10s %7s %11s %11s %11s\n", "section", "seconds", "calls", "RSS end MB",
                  "RSS grow MB", "RSS peak MB");
    os << line;
    for (const auto& s : all_sections)
    {
        std::snprintf(line, sizeof line, "%-58s %10.3f %7ld %11.1f %11.1f %11.1f\n", s.name.c_str(), s.seconds, s.calls,
                      s.rss_mb_after, s.rss_growth_mb, s.rss_peak_mb);
        os << line;
    }
    if (!all_memory.empty())
    {
        os << "data structures:\n";
        for (const auto& m : all_memory)
        {
            std::snprintf(line, sizeof line, "  %-56s %10.2f MB\n", m.name.c_str(), m.megabytes);
            os << line;
        }
    }
    std::snprintf(line, sizeof line, "process memory: current %.1f MB, peak %.1f MB\n", current_rss_mb(),
                  peak_rss_mb());
    os << line;
    return os.str();
}

std::string report_json()
{
    std::lock_guard lock(mutex);
    std::ostringstream os;
    os << "{\"sections\": [";
    for (size_t i = 0; i < all_sections.size(); ++i)
    {
        const auto& s = all_sections[i];
        os << (i ? ", " : "") << "{\"name\": \"" << s.name << "\", \"seconds\": " << s.seconds
           << ", \"calls\": " << s.calls << ", \"rss_mb_after\": " << s.rss_mb_after
           << ", \"rss_growth_mb\": " << s.rss_growth_mb << ", \"rss_peak_mb\": " << s.rss_peak_mb << "}";
    }
    os << "], \"memory\": [";
    for (size_t i = 0; i < all_memory.size(); ++i)
    {
        os << (i ? ", " : "") << "{\"name\": \"" << all_memory[i].name << "\", \"mb\": " << all_memory[i].megabytes
           << "}";
    }
    os << "], \"rss_mb\": " << current_rss_mb() << ", \"peak_rss_mb\": " << peak_rss_mb() << "}";
    return os.str();
}

void reset()
{
    std::lock_guard lock(mutex);
    all_sections.clear();
    index_of.clear();
    all_memory.clear();
}

} // namespace mesh_tools::bem::profile

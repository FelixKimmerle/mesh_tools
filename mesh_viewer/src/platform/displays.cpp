#include "displays.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <string_view>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace mesh_tools::viewer
{

std::optional<EdidInfo> parse_edid(const std::vector<unsigned char>& e)
{
    constexpr unsigned char header[8] = {0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00};
    if (e.size() < 128 || !std::equal(std::begin(header), std::end(header), e.begin()))
    {
        return std::nullopt;
    }
    EdidInfo out;
    out.size_mm = {10.0f * e[21], 10.0f * e[22]};
    for (size_t at = 54; at + 18 <= 126; at += 18)
    {
        const unsigned char* d = &e[at];
        if (d[0] == 0 && d[1] == 0)
        {
            if (d[3] == 0xfc) // the name, ended by a line feed
            {
                out.name.assign(reinterpret_cast<const char*>(d + 5), 13);
                out.name.erase(std::min(out.name.find('\n'), out.name.size()));
                out.name.erase(out.name.find_last_not_of(' ') + 1);
            }
            continue;
        }
        if (out.resolution.x() == 0) // the first detailed timing: the preferred mode
        {
            out.resolution = {d[2] | (d[4] & 0xf0) << 4, d[5] | (d[7] & 0xf0) << 4};
            const Eigen::Vector2f mm(float(d[12] | (d[14] & 0xf0) << 4), float(d[13] | (d[14] & 0x0f) << 8));
            // (some displays put an aspect ratio there: 16 x 9 "mm")
            if (mm.minCoeff() > 50.0f)
            {
                out.size_mm = mm;
            }
        }
    }
    if (out.size_mm.minCoeff() < 50.0f)
    {
        return std::nullopt; // a projector, or unknown
    }
    return out;
}

namespace
{

#ifdef _WIN32

std::optional<EdidInfo> edid_of(const SDL_Rect& bounds, const std::string&, const Eigen::Vector2i&, size_t)
{
    // monitor -> its device -> the EDID Windows keeps in the registry
    const POINT middle{bounds.x + bounds.w / 2, bounds.y + bounds.h / 2};
    MONITORINFOEXW info{};
    info.cbSize = sizeof(info);
    const HMONITOR monitor = MonitorFromPoint(middle, MONITOR_DEFAULTTONULL);
    if (!monitor || !GetMonitorInfoW(monitor, &info))
    {
        return std::nullopt;
    }
    DISPLAY_DEVICEW device{};
    device.cb = sizeof(device);
    constexpr DWORD interface_name = 1; // EDD_GET_DEVICE_INTERFACE_NAME
    if (!EnumDisplayDevicesW(info.szDevice, 0, &device, interface_name))
    {
        return std::nullopt;
    }
    // "\\?\DISPLAY#AOC2790#5&2ab...#{guid}" -> "DISPLAY\AOC2790\5&2ab..."
    std::wstring id = device.DeviceID;
    if (!id.starts_with(L"\\\\?\\"))
    {
        return std::nullopt;
    }
    id = id.substr(4, id.rfind(L'#') - 4);
    std::replace(id.begin(), id.end(), L'#', L'\\');
    const std::wstring path = L"SYSTEM\\CurrentControlSet\\Enum\\" + id + L"\\Device Parameters";
    HKEY key = nullptr;
    if (RegOpenKeyExW(HKEY_LOCAL_MACHINE, path.c_str(), 0, KEY_READ, &key) != ERROR_SUCCESS)
    {
        return std::nullopt;
    }
    std::vector<unsigned char> data(1024);
    DWORD size = static_cast<DWORD>(data.size());
    const LSTATUS status = RegQueryValueExW(key, L"EDID", nullptr, nullptr, data.data(), &size);
    RegCloseKey(key);
    if (status != ERROR_SUCCESS)
    {
        return std::nullopt;
    }
    data.resize(size);
    return parse_edid(data);
}

#else

std::vector<EdidInfo> connected_edids()
{
    std::vector<EdidInfo> out;
    std::error_code ec;
    for (const auto& entry : std::filesystem::directory_iterator("/sys/class/drm", ec))
    {
        std::ifstream in(entry.path() / "edid", std::ios::binary);
        const std::vector<unsigned char> data{std::istreambuf_iterator<char>(in), {}};
        if (const auto info = parse_edid(data))
        {
            out.push_back(*info);
        }
    }
    return out;
}

// By name (compositors build the display's name from the EDID), else by resolution; the only one if
// there is just one display.
std::optional<EdidInfo> edid_of(const SDL_Rect&, const std::string& name, const Eigen::Vector2i& pixels,
                                size_t displays)
{
    const std::vector<EdidInfo> all = connected_edids();
    for (const EdidInfo& e : all)
    {
        if (!e.name.empty() && name.find(e.name) != std::string::npos)
        {
            return e;
        }
    }
    if (all.size() == 1 && displays == 1)
    {
        return all.front();
    }
    const auto matches = [&](const EdidInfo& e) { return e.resolution == pixels; };
    if (std::count_if(all.begin(), all.end(), matches) == 1)
    {
        return *std::find_if(all.begin(), all.end(), matches);
    }
    return std::nullopt;
}

#endif

} // namespace

std::vector<DisplayInfo> list_displays()
{
    std::vector<DisplayInfo> out;
    int count = 0;
    SDL_DisplayID* ids = SDL_GetDisplays(&count);
    for (int i = 0; ids && i < count; ++i)
    {
        DisplayInfo d;
        d.id = ids[i];
        const char* name = SDL_GetDisplayName(d.id);
        d.name = name ? name : std::format("Display {}", i + 1);
        SDL_GetDisplayBounds(d.id, &d.bounds);
        Eigen::Vector2i pixels(d.bounds.w, d.bounds.h);
        if (const SDL_DisplayMode* mode = SDL_GetDesktopDisplayMode(d.id))
        {
            pixels = {static_cast<int>(std::lround(float(mode->w) * mode->pixel_density)),
                      static_cast<int>(std::lround(float(mode->h) * mode->pixel_density))};
        }
        if (const auto edid = edid_of(d.bounds, d.name, pixels, static_cast<size_t>(count)))
        {
            d.size_mm = edid->size_mm;
            if (edid->name.size() > 1 && d.name.find(edid->name) == std::string::npos)
            {
                d.name = edid->name;
            }
            // turned by 90 degrees
            if ((pixels.x() < pixels.y()) != (d.size_mm->x() < d.size_mm->y()))
            {
                std::swap(d.size_mm->x(), d.size_mm->y());
            }
        }
        out.push_back(d);
    }
    SDL_free(ids);
    const SDL_DisplayID primary = SDL_GetPrimaryDisplay();
    std::stable_partition(out.begin(), out.end(), [&](const DisplayInfo& d) { return d.id == primary; });
    for (size_t i = 0; i < out.size(); ++i)
    {
        const std::string name = out[i].name;
        int same = 1;
        for (size_t j = i + 1; j < out.size(); ++j)
        {
            if (out[j].name == name)
            {
                out[j].name = std::format("{} ({})", name, ++same);
            }
        }
    }
    return out;
}

WindowPlacement window_placement(SDL_Window* window, const DisplayInfo& display)
{
    int w = 0, h = 0;
    SDL_GetWindowSize(window, &w, &h);
    const SDL_WindowFlags flags = SDL_GetWindowFlags(window);
    if (flags & SDL_WINDOW_FULLSCREEN)
    {
        return {};
    }
    const char* driver = SDL_GetCurrentVideoDriver();
    if (driver && std::string_view(driver) == "wayland")
    {
        // A panel or dock usually takes the top (GNOME) or the bottom; a maximized window touches
        // the opposite edge. Assume the panel at the top. Other windows: somewhere in the middle.
        const float left = 0.5f * float(display.bounds.w - w), below = float(display.bounds.h - h);
        return {{left, flags & SDL_WINDOW_MAXIMIZED ? below : 0.5f * below}, false};
    }
    int x = 0, y = 0;
    SDL_GetWindowPosition(window, &x, &y);
    return {{float(x - display.bounds.x), float(y - display.bounds.y)}, true};
}

} // namespace mesh_tools::viewer

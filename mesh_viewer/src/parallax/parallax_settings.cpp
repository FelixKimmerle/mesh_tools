#include "parallax_settings.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <format>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string_view>
#include <type_traits>

namespace mesh_tools::viewer::parallax
{

namespace
{

// Lists every setting once; `io` writes or reads it.
template <typename Io> void visit(Io& io, ParallaxSettings& s)
{
    io("motion", s.motion, 0.0f, 5.0f);
    io("relief", s.relief, 0.1f, 5.0f);
    io("behind", s.behind, -1.0f, 3.0f);
    io("rest_distance", s.rest_distance, 100.0f, 10000.0f);
    io("centered_at_rest", s.centered_at_rest);
    io("rest_x", s.rest.x(), -5000.0f, 5000.0f);
    io("rest_y", s.rest.y(), -5000.0f, 5000.0f);
    io("box", s.box);
    io("smoothing", s.smoothing, 0.0f, 10.0f);
    io("latency_ms", s.latency_ms, 0.0f, 150.0f);
    io("glide_ms", s.glide_ms, 0.0f, 500.0f);
    io("hold_seconds", s.hold_seconds, 0.0f, 60.0f);
    io("viewer", s.viewer, ViewerChoice::Middle);
    io("camera", s.camera.source);
    io("camera_width", s.camera.width, 160, 7680);
    io("camera_height", s.camera.height, 120, 4320);
    io("camera_fps", s.camera.fps, 1, 240);
    io("camera_hold_rate", s.camera.hold_frame_rate);
    io("camera_quarter_turns", s.camera.quarter_turns, 0, 3);
    io("camera_fov", s.tracker.camera_fov, 20.0f, 150.0f);
    io("eye_distance", s.tracker.eye_distance, 40.0f, 90.0f);
    io("max_people", s.tracker.max_people, 1, 8);
    io("detector_size", s.tracker.detector_size, 160, 1920);
    io("detection_interval", s.tracker.detection_interval, 0.05f, 10.0f);
    io("mount_x", s.mount.offset.x(), -5000.0f, 5000.0f);
    io("mount_y", s.mount.offset.y(), -5000.0f, 5000.0f);
    io("mount_z", s.mount.offset.z(), -5000.0f, 5000.0f);
    io("mount_tilt", s.mount.tilt, -90.0f, 90.0f);
    io("mount_yaw", s.mount.yaw, -180.0f, 180.0f);
    io("mount_roll", s.mount.roll, -180.0f, 180.0f);
    io("auto_display_size", s.auto_display_size);
    io("display_width", s.display_size.x(), 50.0f, 10000.0f);
    io("display_height", s.display_size.y(), 50.0f, 10000.0f);
    io("show_camera", s.show_camera);
    io("mirror", s.mirror);
    io("camera_view_width", s.camera_view_width, 0.1f, 1.0f);
    int outputs = static_cast<int>(s.outputs.size());
    io("outputs", outputs, 0, 8);
    s.outputs.resize(static_cast<size_t>(outputs));
    for (size_t i = 0; i < s.outputs.size(); ++i)
    {
        OutputSettings& o = s.outputs[i];
        const std::string p = std::format("output{}_", i + 1);
        io(p + "open", o.open);
        io(p + "display", o.display);
        io(p + "auto_size", o.auto_size);
        io(p + "width", o.pose.size.x(), 50.0f, 10000.0f);
        io(p + "height", o.pose.size.y(), 50.0f, 10000.0f);
        io(p + "x", o.pose.center.x(), -20000.0f, 20000.0f);
        io(p + "y", o.pose.center.y(), -20000.0f, 20000.0f);
        io(p + "z", o.pose.center.z(), -20000.0f, 20000.0f);
        io(p + "yaw", o.pose.yaw, -180.0f, 180.0f);
        io(p + "pitch", o.pose.pitch, -90.0f, 90.0f);
        io(p + "continue_scene", o.continue_scene);
        io(p + "same_viewer", o.same_viewer);
        io(p + "viewer", o.viewer, ViewerChoice::Middle);
    }
}

struct Writer
{
    std::string text = "# mesh_viewer: parallax view\n";
    void line(std::string_view name, const std::string& value)
    {
        text += std::format("{}={}\n", name, value);
    }
    void operator()(std::string_view name, const float& v, float, float)
    {
        line(name, std::format("{}", v));
    }
    void operator()(std::string_view name, const int& v, int, int)
    {
        line(name, std::format("{}", v));
    }
    void operator()(std::string_view name, const bool& v)
    {
        line(name, v ? "1" : "0");
    }
    void operator()(std::string_view name, const ViewerChoice& v, ViewerChoice)
    {
        line(name, std::format("{}", static_cast<int>(v)));
    }
    void operator()(std::string_view name, const std::string& v)
    {
        std::string one_line = v;
        std::replace_if(one_line.begin(), one_line.end(), [](char c) { return c == '\n' || c == '\r'; }, ' ');
        line(name, one_line);
    }
};

struct Reader
{
    explicit Reader(const std::string& t) : text(t)
    {
    }
    const std::string& text;

    // The value of the last line `name=...`, if any.
    const std::string* find(std::string_view name)
    {
        std::istringstream in(text);
        bool found = false;
        for (std::string l; std::getline(in, l);)
        {
            if (l.size() > name.size() && l[name.size()] == '=' && l.starts_with(name))
            {
                value = l.substr(name.size() + 1);
                if (!value.empty() && value.back() == '\r')
                {
                    value.pop_back();
                }
                found = true;
            }
        }
        return found ? &value : nullptr;
    }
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
    void operator()(std::string_view name, ViewerChoice& v, ViewerChoice last)
    {
        if (int i = 0; number(name, i))
        {
            v = static_cast<ViewerChoice>(std::clamp(i, 0, static_cast<int>(last)));
        }
    }
    void operator()(std::string_view name, std::string& v)
    {
        if (const std::string* s = find(name))
        {
            v = *s;
        }
    }

  private:
    std::string value;
};

} // namespace

std::string to_text(const ParallaxSettings& settings)
{
    Writer w;
    ParallaxSettings copy = settings;
    visit(w, copy);
    return w.text;
}

ParallaxSettings parallax_settings_from_text(const std::string& text)
{
    ParallaxSettings s;
    Reader r(text);
    visit(r, s);
    return s;
}

void save_parallax_settings(const ParallaxSettings& settings, const std::filesystem::path& path)
{
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);
    std::ofstream(path, std::ios::binary) << to_text(settings);
}

ParallaxSettings load_parallax_settings(const std::filesystem::path& path)
{
    std::ifstream in(path, std::ios::binary);
    if (!in)
    {
        return {};
    }
    return parallax_settings_from_text({std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()});
}

} // namespace mesh_tools::viewer::parallax

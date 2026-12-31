#include "parallax_ui.hpp"

#include "panel_names.hpp"
#include "widgets.hpp"

#include <imgui_internal.h> // FindWindowByName

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <numbers>
#include <string>

namespace mesh_tools::viewer
{

namespace
{

using parallax::ParallaxController;
using parallax::ParallaxSettings;
using parallax::ViewerChoice;
using tracking::TrackingState;

constexpr ImU32 viewer_color = IM_COL32(110, 230, 120, 255); // whose eyes a display follows
constexpr ImU32 other_color = IM_COL32(150, 180, 210, 255);  // other people
constexpr ImU32 reject_color = IM_COL32(240, 150, 60, 200);  // looks like a face but is none
constexpr ImU32 dim_color = IM_COL32(130, 140, 150, 255);

bool is_followed(const ParallaxController& p, int id)
{
    for (size_t i = 0; i <= p.settings.outputs.size(); ++i)
    {
        if (p.viewer_of(i) == id)
        {
            return true;
        }
    }
    return false;
}

void status_line(ParallaxController& p)
{
    if (!p.enabled())
    {
        ImGui::TextDisabled("Off. The camera is closed.");
        return;
    }
    if (p.fixed_eye)
    {
        ImGui::TextDisabled("Fixed eye position (command line).");
        return;
    }
    switch (p.tracking().state())
    {
    case TrackingState::Off:
    case TrackingState::Starting:
        ImGui::TextDisabled("Opening the camera ...");
        break;
    case TrackingState::Failed:
        ImGui::PushStyleColor(ImGuiCol_Text, reject_color);
        widgets::wrapped_text(p.tracking().error());
        ImGui::PopStyleColor();
        ImGui::TextDisabled("Trying again ...");
        break;
    case TrackingState::Running:
        widgets::wrapped_text(p.tracking().camera_name());
        if (const auto& f = p.frame())
        {
            ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetColorU32(ImGuiCol_TextDisabled));
            widgets::wrapped_text(std::format("{:.0f} images/s, {:.0f} ms per image, {:.0f} ms old when used", f->fps,
                                              f->tracking_ms, f->latency_ms));
            ImGui::PopStyleColor();
            if (f->fps > 0.0f && f->fps < 22.0f)
            {
                ImGui::PushStyleColor(ImGuiCol_Text, reject_color);
                widgets::wrapped_text(
                    "Few images per second: more light helps (the camera exposes longer in the dark).");
                ImGui::PopStyleColor();
            }
        }
        break;
    }
}

bool viewer_combo(const char* label, ViewerChoice& choice)
{
    const char* names[] = {"First stays", "Nearest", "Who looks at it", "Pinned", "Middle of all"};
    int current = static_cast<int>(choice);
    const bool changed = ImGui::Combo(label, &current, names, IM_ARRAYSIZE(names));
    choice = static_cast<ViewerChoice>(current);
    widgets::item_tooltip("Whose eyes the image is drawn for when several people are in view. A display can only be "
                          "right for one position at a time.\n"
                          "First stays: until they leave, then the nearest\n"
                          "Nearest: to the display\n"
                          "Who looks at it: whoever turns their face to the display\n"
                          "Pinned: click a face in the camera picture\n"
                          "Middle of all: a compromise, a bit wrong for everybody");
    return changed;
}

// The room from above (x, z) or from the side (z, y), to scale.
void draw_room(const ParallaxController& p, bool from_above, float height)
{
    const ParallaxSettings& s = p.settings;
    const float width = ImGui::GetContentRegionAvail().x;
    const ImVec2 min = ImGui::GetCursorScreenPos(), max(min.x + width, min.y + height);
    ImGui::Dummy(ImVec2(width, height));
    if (width < 10.0f)
    {
        return;
    }
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->PushClipRect(min, max, true);
    dl->AddRectFilled(min, max, IM_COL32(12, 15, 18, 255), 4.0f);

    // What has to fit in: displays, viewers and some room in front.
    using V2 = Eigen::Vector2f;
    const auto flat = [&](const Eigen::Vector3f& v) { return from_above ? V2(v.x(), v.z()) : V2(v.z(), -v.y()); };
    std::vector<parallax::DisplayPose> displays{p.main_display};
    for (const auto& o : s.outputs)
    {
        displays.push_back(o.pose);
    }
    V2 lo = flat({0, 300, -100}), hi = flat({0, -300, 1500});
    const auto include = [&](const Eigen::Vector3f& v) {
        lo = lo.cwiseMin(flat(v));
        hi = hi.cwiseMax(flat(v));
    };
    include({0, -300, -100});
    include({0, 500, 1500});
    const auto edge = [&](const parallax::DisplayPose& d, float side) -> Eigen::Vector3f {
        const Eigen::Vector3f local = from_above ? Eigen::Vector3f(0.5f * side * d.size.x(), 0, 0)
                                                 : Eigen::Vector3f(0, 0.5f * side * d.size.y(), 0);
        return d.center + d.rotation() * local;
    };
    for (const auto& d : displays)
    {
        include(edge(d, -1.0f));
        include(edge(d, 1.0f));
    }
    for (const auto& v : p.viewers())
    {
        include(v.eyes);
    }
    const V2 middle = 0.5f * (lo + hi), size = hi - lo;
    const float scale = 0.92f * std::min(width / size.x(), height / size.y());
    const auto at = [&](const Eigen::Vector3f& v) {
        const V2 q = (flat(v) - middle) * scale;
        return ImVec2(0.5f * (min.x + max.x) + q.x(), 0.5f * (min.y + max.y) + q.y());
    };

    // the camera and what it sees
    const Eigen::Vector3f camera = s.mount.position(p.main_display);
    const float half = std::tan(0.5f * s.tracker.camera_fov * std::numbers::pi_v<float> / 180.0f);
    const float ratio =
        float(std::min(s.camera.width, s.camera.height)) / float(std::max(s.camera.width, s.camera.height));
    const bool upright = s.camera.quarter_turns % 2 != 0;
    const float reach = 6000.0f, side = half * (from_above == !upright ? 1.0f : ratio);
    const Eigen::Matrix3f R = s.mount.rotation();
    const auto ray = [&](float k) -> Eigen::Vector3f {
        return camera + R * (from_above ? Eigen::Vector3f(k * side, 0, 1) : Eigen::Vector3f(0, k * side, 1)) * reach;
    };
    dl->AddTriangleFilled(at(camera), at(ray(-1)), at(ray(1)), IM_COL32(90, 160, 220, 28));
    dl->AddLine(at(camera), at(ray(-1)), IM_COL32(90, 160, 220, 90));
    dl->AddLine(at(camera), at(ray(1)), IM_COL32(90, 160, 220, 90));
    dl->AddCircleFilled(at(camera), 3.0f, IM_COL32(120, 190, 240, 255));

    for (size_t i = 0; i < displays.size(); ++i)
    {
        dl->AddLine(at(edge(displays[i], -1.0f)), at(edge(displays[i], 1.0f)), IM_COL32(235, 235, 235, 255), 4.0f);
        const std::string label = std::format("{}", i + 1);
        const Eigen::Vector3f behind = displays[i].center - displays[i].rotation().col(2) * (14.0f / scale);
        const ImVec2 t = at(behind), ts = ImGui::CalcTextSize(label.c_str());
        dl->AddText(ImVec2(t.x - 0.5f * ts.x, t.y - 0.5f * ts.y), dim_color, label.c_str());
        if (p.showing())
        {
            dl->AddLine(at(p.eye(i)), at(displays[i].center), IM_COL32(110, 230, 120, 70));
        }
    }
    if (p.showing())
    {
        dl->AddCircle(at(p.eye(0)), 6.0f, viewer_color, 0, 1.5f);
    }
    for (const auto& v : p.viewers())
    {
        const ImU32 color = !v.visible ? dim_color : is_followed(p, v.id) ? viewer_color : other_color;
        const ImVec2 a = at(v.eyes), b = at(v.eyes + v.facing * 180.0f);
        dl->AddCircleFilled(a, 4.5f, color);
        dl->AddLine(a, b, color, 2.0f);
        dl->AddText(ImVec2(a.x + 8.0f, a.y + 2.0f), color, std::format("{}", v.id).c_str());
    }
    dl->AddText(ImVec2(min.x + 6.0f, min.y + 4.0f), dim_color, from_above ? "from above" : "from the side");
    dl->PopClipRect();
}

void effect_section(ParallaxController& p)
{
    ParallaxSettings& s = p.settings;
    ImGui::SeparatorText("Effect");
    ImGui::SliderFloat("Motion", &s.motion, 0.0f, 3.0f, "%.2f x");
    widgets::item_tooltip("How much the view turns when you move.\n1: like looking through a real window; more "
                          "exaggerates it. (Ctrl + click a slider to type a number.)");
    ImGui::SliderFloat("Depth", &s.relief, 0.2f, 3.0f, "%.2f x", ImGuiSliderFlags_Logarithmic);
    widgets::item_tooltip("Stretches the scene in depth. 1: undistorted, flatter below, deeper above");
    behind_glass_slider(s.behind);
    widgets::checkbox("Box behind the glass (Shift+P)", &s.box);
    widgets::item_tooltip(
        "A grid box as wide and high as the 3D view and as deep as the scene, on every display. Its front edge is the "
        "glass: it stays at the edges of the view while you move. Useful to judge the settings above and below, and a "
        "known shape makes the depth easier to see.");
    if (ImGui::SmallButton("Real window"))
    {
        s.motion = s.relief = 1.0f;
        s.centered_at_rest = false;
    }
    widgets::item_tooltip("Motion 1, depth 1: the geometry of a real window");
}

void viewers_section(ParallaxController& p)
{
    ParallaxSettings& s = p.settings;
    ImGui::SeparatorText("Viewers");
    viewer_combo("Follow", s.viewer);
    if (p.viewers().empty())
    {
        ImGui::TextDisabled(p.enabled() ? "Nobody in view" : "-");
    }
    for (const auto& v : p.viewers())
    {
        ImGui::PushID(v.id);
        const bool followed = is_followed(p, v.id);
        ImGui::PushStyleColor(ImGuiCol_Text, !v.visible ? dim_color : followed ? viewer_color : other_color);
        widgets::wrapped_text(std::format("{}: {:.0f} cm away, {:.0f} {}, {:.0f} {}{}", v.id, 0.1f * v.eyes.norm(),
                                          0.1f * std::abs(v.eyes.x()), v.eyes.x() < 0 ? "left" : "right",
                                          0.1f * std::abs(v.eyes.y()), v.eyes.y() < 0 ? "below" : "above",
                                          v.visible ? "" : " (lost)"));
        ImGui::PopStyleColor();
        widgets::same_line_if_fits(widgets::button_width("Pin", true));
        if (ImGui::SmallButton("Pin"))
        {
            p.pin(0, v.id);
        }
        widgets::item_tooltip("Always follow this person");
        ImGui::PopID();
    }
    ImGui::SliderFloat("Hold when lost", &s.hold_seconds, 0.0f, 20.0f, "%.1f s");
    widgets::item_tooltip("Nobody in view: the picture stays for this long, then returns to the resting position");
}

void calibration_section(ParallaxController& p, ParallaxPanelState& state)
{
    ParallaxSettings& s = p.settings;
    const bool seen = !p.viewers().empty() && p.viewer_of(0) != 0;
    ImGui::SeparatorText("Calibration");
    ImGui::BeginDisabled(!seen);
    if (ImGui::Button("My eyes are level with the camera"))
    {
        p.aim_camera_here();
    }
    ImGui::EndDisabled();
    widgets::item_tooltip("Finds the camera's direction: hold your head right in front of the camera, eyes on its "
                          "height, at any distance, and press this.");
    ImGui::BeginDisabled(!seen);
    ImGui::SetNextItemWidth(6.0f * ImGui::GetFontSize());
    ImGui::DragFloat("##known", &state.known_distance, 1.0f, 200.0f, 3000.0f, "%.0f mm");
    ImGui::SameLine();
    if (ImGui::Button("is my distance to the camera"))
    {
        p.set_distance_here(state.known_distance);
    }
    ImGui::EndDisabled();
    widgets::item_tooltip(
        "Finds the camera's field of view: measure from the camera to your eyes, enter it, press this.");
    ImGui::BeginDisabled(!seen);
    if (ImGui::Button("This is my resting position"))
    {
        p.set_rest_here();
    }
    ImGui::EndDisabled();
    widgets::item_tooltip(
        "From here, the scene is as large as in the usual view; the view returns here when nobody is in view.");
    widgets::checkbox("Straight view from the resting position", &s.centered_at_rest);
    widgets::item_tooltip("Off: a real window, which you see from above when your eyes are above the display.\n"
                          "On: from your resting position you see the scene straight on, as in the usual view.");
    ImGui::DragFloat("Camera view angle", &s.tracker.camera_fov, 0.1f, 20.0f, 150.0f, "%.1f°");
    widgets::item_tooltip("Along the longer side of the picture. Too small: you seem farther away than you are");
    ImGui::DragFloat("Camera tilt", &s.mount.tilt, 0.1f, -90.0f, 90.0f, "%.1f°");
    widgets::item_tooltip("Upwards");
    ImGui::DragFloat("Camera turn", &s.mount.yaw, 0.1f, -180.0f, 180.0f, "%.1f°");
    widgets::item_tooltip("To your right");
    ImGui::DragFloat("Camera roll", &s.mount.roll, 0.1f, -180.0f, 180.0f, "%.1f°");
    ImGui::DragFloat3("Camera place", s.mount.offset.data(), 1.0f, -5000.0f, 5000.0f, "%.0f");
    widgets::item_tooltip("Of its lens in mm from the middle of the display's top edge: right, up, towards you");
    ImGui::DragFloat("Eye distance", &s.tracker.eye_distance, 0.1f, 40.0f, 90.0f, "%.1f mm");
    widgets::item_tooltip("Between your pupils (63 mm on average): the size of everybody's head");
}

void motion_section(ParallaxSettings& s)
{
    ImGui::SeparatorText("Following");
    ImGui::SliderFloat("Smoothing", &s.smoothing, 0.0f, 5.0f, "%.2f");
    widgets::item_tooltip(
        "Less: quicker, but the picture trembles with the camera's noise. 1: tuned for a 30 Hz webcam");
    if (ImGui::SliderFloat("Look ahead", &s.latency_ms, 0.0f, 150.0f, "%.0f ms"))
    {
        s.auto_latency = false;
    }
    widgets::item_tooltip(
        "Delay of camera and display that is made up for by predicting your motion.\n"
        "Too little: the scene swims after you. Too much: it trembles, and overshoots when you stop.");
    widgets::checkbox("Automatic look ahead", &s.auto_latency);
    widgets::item_tooltip(
        "Moves the slider: further ahead when the camera takes fewer images per second, as in the dark. "
        "Moving it yourself switches this off");
    ImGui::SliderFloat("Glide", &s.glide_ms, 0.0f, 200.0f, "%.0f ms");
    widgets::item_tooltip("Spreads the corrections of each camera image over the display's frames");
}

void camera_section(ParallaxController& p, ParallaxPanelState& state)
{
    ParallaxSettings& s = p.settings;
    ImGui::SeparatorText("Camera");
    const auto name_of = [&](const std::string& id) -> std::string {
        for (const auto& c : state.cameras)
        {
            if (c.id == id)
            {
                return c.name;
            }
        }
        return id.empty() ? "First camera" : id;
    };
    if (ImGui::BeginCombo("Device", name_of(s.camera.source).c_str()))
    {
        if (!state.cameras_listed)
        {
            state.cameras = tracking::list_cameras();
            state.cameras_listed = true;
        }
        if (ImGui::Selectable("First camera", s.camera.source.empty()))
        {
            s.camera.source.clear();
        }
        for (const auto& c : state.cameras)
        {
            ImGui::PushID(c.id.c_str());
            const std::string label = c.id == c.name ? c.name : std::format("{} ({})", c.name, c.id);
            if (ImGui::Selectable(label.c_str(), s.camera.source == c.id))
            {
                s.camera.source = c.id;
            }
            ImGui::PopID();
        }
        ImGui::EndCombo();
    }
    else
    {
        state.cameras_listed = false;
    }
    constexpr std::array<std::array<int, 2>, 5> sizes = {
        {{640, 480}, {1280, 720}, {1280, 960}, {1920, 1080}, {2560, 1440}}};
    if (ImGui::BeginCombo("Picture", std::format("{} x {}", s.camera.width, s.camera.height).c_str()))
    {
        for (const auto& [w, h] : sizes)
        {
            if (ImGui::Selectable(std::format("{} x {}", w, h).c_str(), s.camera.width == w && s.camera.height == h))
            {
                s.camera.width = w;
                s.camera.height = h;
            }
        }
        ImGui::EndCombo();
    }
    widgets::item_tooltip("The closest size the camera has is used. Larger: more exact far away, a few ms slower");
    if (ImGui::BeginCombo("Rate", std::format("{} Hz", s.camera.fps).c_str()))
    {
        for (const int fps : {15, 30, 60, 90, 120})
        {
            if (ImGui::Selectable(std::format("{} Hz", fps).c_str(), s.camera.fps == fps))
            {
                s.camera.fps = fps;
            }
        }
        ImGui::EndCombo();
    }
    const char* turns[] = {"Upright", "Turned right (90°)", "Upside down", "Turned left (90°)"};
    int turn = (4 - s.camera.quarter_turns) % 4; // what the camera is turned by; its pictures go back
    if (ImGui::Combo("Mounted", &turn, turns, IM_ARRAYSIZE(turns)))
    {
        s.camera.quarter_turns = (4 - turn) % 4;
    }
    widgets::item_tooltip("A camera mounted sideways sees much more above and below (as seen from behind the camera)");
    widgets::checkbox("Hold the frame rate in the dark", &s.camera.hold_frame_rate);
    widgets::item_tooltip("Cameras expose longer in the dark and deliver fewer images. On: ask the camera to keep the "
                          "rate, with a darker or noisier picture (Linux; restored when the camera is closed). Not all "
                          "cameras can; with more light all keep it.");
    ImGui::SliderInt("People", &s.tracker.max_people, 1, 8);
    widgets::item_tooltip("Faces followed at the same time, 2 to 3 ms of a processor core each");
    if (ImGui::BeginCombo("Search size", std::format("{} px", s.tracker.detector_size).c_str()))
    {
        for (const int size : {320, 480, 640, 960, 1280})
        {
            if (ImGui::Selectable(std::format("{} px", size).c_str(), s.tracker.detector_size == size))
            {
                s.tracker.detector_size = size;
            }
        }
        ImGui::EndCombo();
    }
    widgets::item_tooltip("Resolution of the search for new faces. Larger finds people farther away and takes longer");
    ImGui::SliderFloat("Search every", &s.tracker.detection_interval, 0.1f, 3.0f, "%.1f s");
    widgets::checkbox("Show the camera picture", &s.show_camera);
    widgets::checkbox("Mirrored", &s.mirror);
}

// Size and place of a display. True while something changes.
void display_size(const char* id, bool& automatic, Eigen::Vector2f& size, const DisplayInfo* display)
{
    ImGui::PushID(id);
    const bool known = display && display->size_mm;
    widgets::checkbox(known ? "Size from the display" : "Size from the display (unknown)", &automatic);
    float inches = size.norm() / 25.4f;
    ImGui::BeginDisabled(automatic && known);
    if (ImGui::DragFloat("Diagonal", &inches, 0.05f, 5.0f, 150.0f, "%.1f inch"))
    {
        const float ratio = display && display->bounds.h > 0 ? float(display->bounds.w) / float(display->bounds.h)
                                                             : size.x() / size.y();
        const float h = inches * 25.4f / std::sqrt(1.0f + ratio * ratio);
        size = {h * ratio, h};
    }
    ImGui::EndDisabled();
    ImGui::PopID();
}

void displays_section(ParallaxController& p, const ParallaxPanelInfo& info, ParallaxPanelActions& actions)
{
    ParallaxSettings& s = p.settings;
    static const std::vector<DisplayInfo> none;
    const std::vector<DisplayInfo>& displays = info.displays ? *info.displays : none;
    const auto find = [&](auto match) -> const DisplayInfo* {
        const auto it = std::find_if(displays.begin(), displays.end(), match);
        return it == displays.end() ? nullptr : &*it;
    };
    ImGui::SeparatorText("Displays");
    const DisplayInfo* main = find([&](const DisplayInfo& d) { return d.id == info.main_display; });
    ImGui::Text("1: %s, %.0f x %.0f mm", main ? main->name.c_str() : "-", p.main_display.size.x(),
                p.main_display.size.y());
    display_size("main", s.auto_display_size, s.display_size, main);
    if (!info.placement_exact)
    {
        ImGui::PushStyleColor(ImGuiCol_Text, reject_color);
        widgets::wrapped_text("Wayland does not tell where this window is: exact in fullscreen, else a guess (it is "
                              "taken as centered; maximized: at the bottom).");
        ImGui::PopStyleColor();
    }
    if (ImGui::Button(info.fullscreen ? "Leave fullscreen (F11)" : "Fullscreen (F11)"))
    {
        actions.toggle_fullscreen = true;
    }

    int remove = -1;
    for (size_t i = 0; i < s.outputs.size(); ++i)
    {
        parallax::OutputSettings& o = s.outputs[i];
        ImGui::PushID(static_cast<int>(i));
        const bool shown = ImGui::TreeNodeEx("output", ImGuiTreeNodeFlags_DefaultOpen, "%d: %s", int(i) + 2,
                                             o.display.empty() ? "another display" : o.display.c_str());
        if (shown)
        {
            const DisplayInfo* d = find([&](const DisplayInfo& x) { return x.name == o.display; });
            ImGui::BeginDisabled(displays.size() < 2);
            widgets::checkbox("Show the scene there", &o.open);
            ImGui::EndDisabled();
            widgets::item_tooltip("A fullscreen window with nothing but the 3D view (Esc there closes it)");
            const char* contents[] = {"The mesh itself", "The scene continued"};
            int content = o.continue_scene ? 1 : 0;
            if (ImGui::Combo("Shows", &content, contents, IM_ARRAYSIZE(contents)))
            {
                o.continue_scene = content == 1;
            }
            widgets::item_tooltip(
                "The mesh itself: in the middle of that display, as on this one\n"
                "The scene continued: the displays are windows into one and the same scene, and their "
                "images fit together. Zoom in until the mesh reaches that display.");
            if (ImGui::BeginCombo("Display", o.display.empty() ? "First free one" : o.display.c_str()))
            {
                if (ImGui::Selectable("First free one", o.display.empty()))
                {
                    o.display.clear();
                }
                for (const DisplayInfo& x : displays)
                {
                    if (x.id != info.main_display && ImGui::Selectable(x.name.c_str(), x.name == o.display))
                    {
                        o.display = x.name;
                    }
                }
                ImGui::EndCombo();
            }
            display_size("size", o.auto_size, o.pose.size, d);
            ImGui::DragFloat3("Middle", o.pose.center.data(), 1.0f, -20000.0f, 20000.0f, "%.0f");
            widgets::item_tooltip("Of its image in mm from the middle of display 1: right, up, towards you");
            ImGui::DragFloat("Turned", &o.pose.yaw, 0.2f, -180.0f, 180.0f, "%.1f°");
            widgets::item_tooltip(
                "About the vertical axis. A display on your left that faces you: more than 0; on your right: less");
            ImGui::DragFloat("Tilted", &o.pose.pitch, 0.2f, -90.0f, 90.0f, "%.1f°");
            widgets::item_tooltip("Upwards");
            if (ImGui::SmallButton("Left of 1"))
            {
                // touching edges, turned towards a viewer in front of display 1
                const float yaw = o.pose.yaw = std::max(std::abs(o.pose.yaw), 1.0f);
                const float a = yaw * std::numbers::pi_v<float> / 180.0f, w = 0.5f * o.pose.size.x();
                o.pose.center = {-0.5f * p.main_display.size.x() - w * std::cos(a), o.pose.center.y(), w * std::sin(a)};
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("Right of 1"))
            {
                o.pose.yaw = -std::max(std::abs(o.pose.yaw), 1.0f);
                const float a = o.pose.yaw * std::numbers::pi_v<float> / 180.0f, w = 0.5f * o.pose.size.x();
                o.pose.center = {0.5f * p.main_display.size.x() + w * std::cos(a), o.pose.center.y(), -w * std::sin(a)};
            }
            widgets::checkbox("Same viewer as display 1", &o.same_viewer);
            widgets::item_tooltip(
                "Off: for a second person in front of that display. Both see the same scene, each from "
                "their own position.");
            if (!o.same_viewer)
            {
                viewer_combo("Follow", o.viewer);
            }
            if (ImGui::SmallButton("Remove"))
            {
                remove = static_cast<int>(i);
            }
            ImGui::TreePop();
        }
        ImGui::PopID();
    }
    if (remove >= 0)
    {
        s.outputs.erase(s.outputs.begin() + remove);
    }
    ImGui::BeginDisabled(s.outputs.size() >= 7);
    if (ImGui::Button("Add a display"))
    {
        parallax::OutputSettings o;
        if (!s.outputs.empty()) // the next one on the other side
        {
            o.pose.center.x() *= -1.0f;
            o.pose.yaw *= -1.0f;
        }
        o.open = displays.size() > 1;
        s.outputs.push_back(o);
    }
    ImGui::EndDisabled();
}

} // namespace

void behind_glass_slider(float& behind)
{
    ImGui::SliderFloat("Behind the glass", &behind, parallax::least_behind, parallax::most_behind, "%.2f");
    widgets::item_tooltip("Where the point you orbit around lies, in heights of the view.\n"
                          "Less than 0: the mesh comes out of the display\n"
                          "0: in the plane of the display, the front of the mesh sticks out of it\n"
                          "0.5 or more: the whole mesh lies behind the display, like in a box\n"
                          "Shift + mouse wheel in the 3D view changes it. The wheel alone changes the size.");
}

ParallaxPanelActions draw_parallax_panel(ParallaxController& p, const ParallaxPanelInfo& info,
                                         ParallaxPanelState& state, bool* open)
{
    ParallaxPanelActions actions;
    // The first time (a saved layout without this panel): a tab next to the settings
    if (const ImGuiWindow* settings = ImGui::FindWindowByName(panel_names::settings); settings && settings->DockId)
    {
        ImGui::SetNextWindowDockID(settings->DockId, ImGuiCond_FirstUseEver);
    }
    ImGui::SetNextWindowSize(ImVec2(24.0f * ImGui::GetFontSize(), 40.0f * ImGui::GetFontSize()),
                             ImGuiCond_FirstUseEver);
    if (ImGui::Begin(panel_names::parallax, open))
    {
        ImGui::PushItemWidth(widgets::item_width_for_labels({"Camera view angle", "Behind the glass"}));
        bool on = p.enabled();
        if (widgets::checkbox("Parallax view (P)", &on))
        {
            actions.toggle = true;
        }
        widgets::item_tooltip("The 3D view becomes a window: the camera follows your eyes, and you can look around the "
                              "objects by moving your head. No picture leaves this program or is saved.");
        status_line(p);
        draw_room(p, /*from_above=*/true, 9.0f * ImGui::GetFontSize());
        draw_room(p, /*from_above=*/false, 6.0f * ImGui::GetFontSize());
        effect_section(p);
        viewers_section(p);
        calibration_section(p, state);
        motion_section(p.settings);
        displays_section(p, info, actions);
        camera_section(p, state);
        ImGui::Spacing();
        if (ImGui::Button("Reset all of this"))
        {
            p.settings = {};
        }
        widgets::item_tooltip("The settings are saved when the viewer closes and restored on the next start.");
        ImGui::PopItemWidth();
    }
    ImGui::End();
    return actions;
}

void draw_camera_view(ParallaxController& p, ImTextureID picture, ImVec2 view_min, ImVec2 view_max)
{
    ParallaxSettings& s = p.settings;
    const auto& frame = p.frame();
    const bool sideways = s.camera.quarter_turns % 2 != 0;
    const float aspect = frame && frame->image.height > 0 ? float(frame->image.width) / float(frame->image.height)
                         : sideways                       ? float(s.camera.height) / float(s.camera.width)
                                                          : float(s.camera.width) / float(s.camera.height);
    const float line = ImGui::GetTextLineHeightWithSpacing();
    const float width =
        std::max(s.camera_view_width * (view_max.x - view_min.x), 160.0f) * (aspect < 1.0f ? 0.5f : 1.0f);
    const ImVec2 size(width, width / aspect);
    const float margin = 10.0f;
    ImGui::SetNextWindowPos(ImVec2(view_min.x + margin, view_max.y - margin - 1.5f * line), ImGuiCond_Appearing,
                            ImVec2(0.0f, 1.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 5.0f);
    const bool visible = ImGui::Begin("Camera##parallax", nullptr,
                                      ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize |
                                          ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoSavedSettings |
                                          ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav);
    ImGui::PopStyleVar(2);
    if (!visible)
    {
        ImGui::End();
        return;
    }
    const ImVec2 min = ImGui::GetCursorScreenPos(), max(min.x + size.x, min.y + size.y);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(min, max, IM_COL32(12, 14, 17, 255), 5.0f);
    if (ImGui::IsWindowHovered() && ImGui::GetIO().MouseWheel != 0.0f)
    {
        s.camera_view_width = std::clamp(s.camera_view_width * (1.0f + 0.1f * ImGui::GetIO().MouseWheel), 0.1f, 1.0f);
    }

    std::string text;
    if (!frame || !picture)
    {
        const std::string error = p.tracking().error();
        text = error.empty() ? "Opening the camera ..." : error;
    }
    else
    {
        const ImVec2 uv0(s.mirror ? 1.0f : 0.0f, 0.0f), uv1(s.mirror ? 0.0f : 1.0f, 1.0f);
        dl->AddImageRounded(picture, min, max, uv0, uv1, IM_COL32_WHITE, 5.0f);
        const float scale = size.x / float(frame->image.width);
        const auto at = [&](const Eigen::Vector2f& q) {
            const float x = q.x() * scale;
            return ImVec2(s.mirror ? max.x - x : min.x + x, min.y + q.y() * scale);
        };
        dl->PushClipRect(min, max, true);
        const auto camera = tracking::CameraIntrinsics::from_fov(
            frame->image.width, frame->image.height, s.tracker.camera_fov * std::numbers::pi_v<float> / 180.0f);
        for (const auto& d : frame->detections)
        {
            const Eigen::Vector2f middle = 0.5f * (d.min + d.max);
            const bool person = std::any_of(frame->people.begin(), frame->people.end(), [&](const tracking::Person& q) {
                return (q.region.center - middle).norm() < 0.5f * q.region.size;
            });
            if (!person && frame->searched)
            {
                dl->AddRect(at(d.min), at(d.max), reject_color, 0.0f, 0, 1.5f);
                const ImVec2 a = at({s.mirror ? d.max.x() : d.min.x(), d.max.y()});
                dl->AddText(ImVec2(a.x, a.y + 1.0f), reject_color, "no face");
            }
        }
        const tracking::Person* clicked = nullptr;
        const tracking::Person* followed = nullptr;
        for (const auto& q : frame->people)
        {
            if (!q.visible)
            {
                continue;
            }
            const bool chosen = is_followed(p, q.id);
            followed = q.id == p.viewer_of(0) ? &q : followed;
            const ImU32 color = chosen ? viewer_color : other_color;
            for (Eigen::Index i = 0; i < q.mesh.points.cols(); i += 3)
            {
                const ImVec2 a = at(q.mesh.points.col(i).head<2>());
                dl->AddRectFilled(ImVec2(a.x - 0.5f, a.y - 0.5f), ImVec2(a.x + 0.8f, a.y + 0.8f),
                                  (color & 0x00ffffff) | (150u << 24));
            }
            const ImVec2 eyes = at(camera.project(q.pose.eyes));
            const ImVec2 ahead = at(camera.project(q.pose.eyes + 90.0f * q.pose.facing()));
            dl->AddLine(eyes, ahead, color, 2.0f);
            dl->AddCircleFilled(eyes, 3.5f, color);
            const Eigen::Vector2f lo = q.mesh.points.topRows<2>().rowwise().minCoeff();
            const Eigen::Vector2f hi = q.mesh.points.topRows<2>().rowwise().maxCoeff();
            const ImVec2 a = at(lo), b = at(hi);
            const ImVec2 box_min(std::min(a.x, b.x), a.y), box_max(std::max(a.x, b.x), b.y);
            const std::string label = std::format("{}  {:.0f} cm", q.id, 0.1f * q.pose.eyes.norm());
            const ImVec2 ts = ImGui::CalcTextSize(label.c_str());
            const ImVec2 t(std::clamp(box_min.x, min.x + 3.0f, std::max(max.x - ts.x - 3.0f, min.x + 3.0f)),
                           std::min(box_max.y + 3.0f, max.y - ts.y - 3.0f));
            dl->AddRectFilled(ImVec2(t.x - 3.0f, t.y - 1.0f), ImVec2(t.x + ts.x + 3.0f, t.y + ts.y + 1.0f),
                              IM_COL32(0, 0, 0, 150), 3.0f);
            dl->AddText(t, color, label.c_str());
            if (ImGui::IsWindowHovered() && ImGui::IsMouseHoveringRect(box_min, box_max))
            {
                dl->AddRect(box_min, box_max, color, 4.0f, 0, 1.5f);
                ImGui::SetTooltip("Click: always follow this person");
                clicked = ImGui::IsMouseReleased(ImGuiMouseButton_Left) &&
                                  ImGui::GetIO().MouseDragMaxDistanceSqr[ImGuiMouseButton_Left] < 9.0f
                              ? &q
                              : clicked;
            }
        }
        if (clicked)
        {
            p.pin(0, clicked->id);
        }
        // The eyes close to the edge: they are about to get lost.
        if (followed)
        {
            const Eigen::Vector2f e = camera.project(followed->pose.eyes).cwiseQuotient(camera.size);
            const char* hint = e.y() < 0.1f                     ? "aim the camera higher"
                               : e.y() > 0.92f                  ? "aim the camera lower"
                               : e.x() < 0.06f || e.x() > 0.94f ? "at the edge of the picture"
                                                                : nullptr;
            if (hint)
            {
                const ImVec2 ts = ImGui::CalcTextSize(hint);
                const ImVec2 t(0.5f * (min.x + max.x - ts.x), min.y + 4.0f);
                dl->AddRectFilled(ImVec2(t.x - 4.0f, t.y - 2.0f), ImVec2(t.x + ts.x + 4.0f, t.y + ts.y + 2.0f),
                                  IM_COL32(120, 60, 0, 210), 3.0f);
                dl->AddText(t, IM_COL32_WHITE, hint);
            }
        }
        dl->PopClipRect();
        text = std::format("{:.0f} images/s  {:.0f} ms", frame->fps, frame->tracking_ms);
    }
    ImGui::Dummy(size);
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + 6.0f);
    ImGui::PushTextWrapPos(size.x - 6.0f);
    ImGui::TextDisabled("%s", text.c_str());
    ImGui::PopTextWrapPos();
    ImGui::End();
}

} // namespace mesh_tools::viewer

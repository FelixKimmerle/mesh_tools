#include "parallax_controller.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace mesh_tools::viewer::parallax
{

namespace
{
constexpr float blend_seconds = 0.5f;    // switching the mode on and off
constexpr float switch_seconds = 0.2f;   // time constant of the glide to another viewer
constexpr float return_seconds = 0.6f;   // ... and back to the rest after everybody left
constexpr float patience_seconds = 1.0f; // a lost viewer keeps the display this long if others are there
constexpr float still_mm = 0.02f;        // changes below this are not worth drawing
} // namespace

void ParallaxController::set_enabled(bool enabled)
{
    m_enabled = enabled;
    if (!enabled)
    {
        m_tracking.stop();
        m_frame.reset();
        m_filters.clear();
        m_viewers.clear();
        for (DisplayState& d : m_displays)
        {
            d.viewer = 0;
        }
    }
}

float ParallaxController::amount() const
{
    return smoothstep01(m_amount);
}

void ParallaxController::take_frame(const tracking::TrackingFrame& frame)
{
    for (const tracking::Person& p : frame.people)
    {
        if (p.visible)
        {
            // filtered in the camera's frame, where the noise is along the axes
            m_filters[p.id].add(p.pose.eyes, frame.time, settings.smoothing);
        }
    }
    std::erase_if(m_filters, [&](const auto& f) {
        return std::none_of(frame.people.begin(), frame.people.end(),
                            [&](const tracking::Person& p) { return p.id == f.first; });
    });
}

int ParallaxController::choose(const DisplayState& state, ViewerChoice choice, const DisplayPose& display) const
{
    const auto present = [&](int id) {
        return id != 0 && std::any_of(m_viewers.begin(), m_viewers.end(), [id](const Viewer& v) { return v.id == id; });
    };
    // Smaller is better. The current viewer has an advantage, so two similar ones do not alternate.
    const auto best = [&](auto cost, float advantage) {
        int id = present(state.viewer) ? state.viewer : 0;
        float lowest = 1e30f;
        for (const Viewer& v : m_viewers)
        {
            const float c = cost(v) - (v.id == state.viewer ? advantage : 0.0f);
            if (v.visible && c < lowest)
            {
                lowest = c;
                id = v.id;
            }
        }
        return id;
    };
    const auto distance = [&](const Viewer& v) { return (v.eyes - display.center).norm(); };
    const auto stays = [&](int id) {
        const auto it = std::find_if(m_viewers.begin(), m_viewers.end(), [id](const Viewer& v) { return v.id == id; });
        const bool others = std::any_of(m_viewers.begin(), m_viewers.end(), [](const Viewer& v) { return v.visible; });
        return id != 0 && it != m_viewers.end() && (it->visible || !others || it->lost_seconds < patience_seconds);
    };
    switch (choice)
    {
    case ViewerChoice::Pinned:
        if (present(state.pinned))
        {
            return state.pinned;
        }
        [[fallthrough]];
    case ViewerChoice::Stay:
    case ViewerChoice::Middle:
        return stays(state.viewer) ? state.viewer : best(distance, 0.0f);
    case ViewerChoice::Nearest:
        return best(distance, 150.0f);
    case ViewerChoice::Facing:
        return best(
            [&](const Viewer& v) {
                const float cosine = v.facing.dot((display.center - v.eyes).normalized());
                return std::acos(std::clamp(cosine, -1.0f, 1.0f)) * 180.0f / std::numbers::pi_v<float>;
            },
            10.0f);
    }
    return 0;
}

void ParallaxController::follow(DisplayState& state, ViewerChoice choice, const DisplayPose& display, double now,
                                float dt, bool new_frame)
{
    const Eigen::Vector3f rest(settings.rest.x(), settings.rest.y(), settings.rest_distance);
    const int viewer = fixed_eye ? 0 : choose(state, choice, display);
    std::optional<Eigen::Vector3f> wanted = fixed_eye;
    Eigen::Vector3f across = Eigen::Vector3f::UnitX();
    if (viewer != 0 && choice == ViewerChoice::Middle)
    {
        Eigen::Vector3f sum = Eigen::Vector3f::Zero();
        for (const Viewer& v : m_viewers)
        {
            sum += v.eyes;
        }
        wanted = sum / float(m_viewers.size());
    }
    else if (viewer != 0)
    {
        const Viewer& v =
            *std::find_if(m_viewers.begin(), m_viewers.end(), [&](const Viewer& v) { return v.id == viewer; });
        wanted = v.eyes;
        across = v.across;
    }

    const bool resting = !wanted && now - state.seen > settings.hold_seconds;
    const Eigen::Vector3f target = wanted ? *wanted : resting ? rest : state.eye;
    if (wanted &&
        (fixed_eye || std::any_of(m_viewers.begin(), m_viewers.end(), [&](const Viewer& v) { return v.visible; })))
    {
        state.seen = now;
    }
    if (!state.valid)
    {
        state.eye = wanted ? *wanted : rest;
        state.offset.setZero();
        state.valid = true;
    }
    else
    {
        // The target jumps when a new image corrects the prediction, or to another viewer. The
        // image keeps its place and catches up over a moment: smooth, without lagging behind.
        const bool switched = viewer != state.viewer || resting != state.resting;
        if (switched)
        {
            state.fade_seconds = resting ? return_seconds : switch_seconds;
        }
        if (switched || new_frame)
        {
            state.offset = state.eye - target;
        }
        if (new_frame && !switched && state.offset.norm() < 5.0f)
        {
            state.fade_seconds = settings.glide_ms * 1e-3f; // arrived
        }
        state.offset *= state.fade_seconds > 0.0f ? std::exp(-dt / state.fade_seconds) : 0.0f;
        const Eigen::Vector3f eye = target + state.offset;
        m_moving = m_moving || (eye - state.eye).norm() > still_mm;
        state.eye = eye;
    }
    // (it only matters in stereo, where it does not have to be as quick)
    constexpr float tilt_seconds = 0.1f;
    state.across += (1.0f - std::exp(-dt / tilt_seconds)) * (across - state.across);
    state.viewer = viewer;
    state.resting = resting;
}

void ParallaxController::update(double now, float dt)
{
    m_moving = false;
    const float before = m_amount;
    m_amount = std::clamp(m_amount + (m_enabled ? dt : -dt) / blend_seconds, 0.0f, 1.0f);
    if (fixed_eye)
    {
        m_amount = m_enabled ? 1.0f : 0.0f; // (screenshots: no animation)
    }
    m_moving = m_amount != before;
    m_displays.resize(1 + settings.outputs.size());
    if (!showing())
    {
        return;
    }

    bool new_frame = false;
    if (m_enabled && !fixed_eye)
    {
        m_tracking.set_settings(settings.tracker);
        m_tracking.start(settings.camera); // (reopens it after a change)
        if (auto latest = m_tracking.latest(); latest != m_frame)
        {
            m_frame = std::move(latest);
            new_frame = m_frame != nullptr;
            if (new_frame)
            {
                take_frame(*m_frame);
                if (settings.auto_latency && m_frame->camera_interval_ms > 0.0f)
                {
                    settings.latency_ms = automatic_latency_ms(m_frame->camera_interval_ms);
                }
            }
        }
    }

    m_viewers.clear();
    if (m_frame)
    {
        const Eigen::Matrix3f to_room = settings.mount.rotation();
        for (const tracking::Person& p : m_frame->people)
        {
            const auto filter = m_filters.find(p.id);
            if (filter == m_filters.end())
            {
                continue;
            }
            // Lost: stay where they were last (no prediction into nowhere).
            const Eigen::Vector3f across = to_room * p.pose.rotation.col(0);
            const Eigen::Vector3f seen =
                p.visible ? filter->second.predict(now + 1e-3 * settings.latency_ms) : filter->second.position();
            m_viewers.push_back({.id = p.id,
                                 .visible = p.visible,
                                 .lost_seconds = p.visible ? 0.0f : static_cast<float>(now - p.last_seen),
                                 .eyes = settings.mount.to_room(seen, main_display),
                                 .facing = to_room * p.pose.facing(),
                                 .across = across.x() < 0.0f ? Eigen::Vector3f(-across) : across});
        }
    }

    follow(m_displays[0], settings.viewer, main_display, now, dt, new_frame);
    for (size_t i = 0; i < settings.outputs.size(); ++i)
    {
        const OutputSettings& output = settings.outputs[i];
        DisplayState& state = m_displays[i + 1];
        if (output.same_viewer)
        {
            const int pinned = state.pinned;
            state = m_displays[0];
            state.pinned = pinned;
        }
        else
        {
            follow(state, output.viewer, output.pose, now, dt, new_frame);
        }
    }
}

WindowEffect ParallaxController::effect() const
{
    return {.motion = settings.motion,
            .relief = settings.relief,
            .behind = settings.behind,
            .rest_distance = settings.rest_distance,
            .rest = settings.rest,
            .centered_at_rest = settings.centered_at_rest};
}

WindowView ParallaxController::main_window(const Camera& camera, const ViewRect& rect) const
{
    const WindowEffect e = effect();
    const WindowView w = main_window_view(virtual_eye(m_displays[0].eye, rect, e), rect, e);
    return blend(neutral_window(camera), w, amount());
}

Camera ParallaxController::output_camera(size_t index, const Camera& main, const ViewRect& main_rect) const
{
    const DisplayPose& pose = settings.outputs[index].pose;
    const Eigen::Vector3f& eye = m_displays[index + 1].eye;
    const ViewRect rect{.center = Eigen::Vector2f::Zero(), .size = pose.size};
    if (settings.outputs[index].continue_scene)
    {
        Camera c = camera_for_display(main, main_rect, pose, rect);
        c.window = window_view(pose.to_display(virtual_eye(eye, main_rect, effect())), rect);
        return c;
    }
    // Like the main display, seen from its own front (where the viewer rests there is not known).
    WindowEffect e = effect();
    e.rest.setZero();
    e.centered_at_rest = false;
    Camera c = main;
    c.window = main_window_view(virtual_eye(pose.to_display(eye), rect, e), rect, e);
    return c;
}

Eigen::Vector3f ParallaxController::across(size_t display) const
{
    const Eigen::Vector3f& room = m_displays[display].across;
    return ((display == 0 ? main_display : settings.outputs[display - 1].pose).rotation().transpose() * room)
        .normalized();
}

std::optional<float> ParallaxController::seen_distance() const
{
    const DisplayState& state = m_displays[0];
    if (!m_enabled || !state.valid || state.resting)
    {
        return std::nullopt;
    }
    return main_display.to_display(state.eye).z();
}

void ParallaxController::pin(size_t display, int viewer)
{
    if (display < m_displays.size())
    {
        m_displays[display].pinned = viewer;
        (display == 0 ? settings.viewer : settings.outputs[display - 1].viewer) = ViewerChoice::Pinned;
    }
}

void ParallaxController::set_rest_here()
{
    const Eigen::Vector3f& eye = m_displays[0].eye;
    settings.rest = eye.head<2>();
    settings.rest_distance = std::clamp(eye.z(), 100.0f, 10000.0f);
}

void ParallaxController::aim_camera_here()
{
    const auto filter = m_filters.find(m_displays[0].viewer);
    if (filter != m_filters.end())
    {
        settings.mount.aim_from_level_eyes(filter->second.position());
    }
}

void ParallaxController::set_distance_here(float distance)
{
    const auto filter = m_filters.find(m_displays[0].viewer);
    if (filter == m_filters.end() || !(distance > 0.0f))
    {
        return;
    }
    // The size in the image stays: focal length ~ distance.
    const float half = std::tan(settings.tracker.camera_fov * std::numbers::pi_v<float> / 360.0f);
    const float corrected = half * filter->second.position().norm() / distance;
    settings.tracker.camera_fov = std::clamp(std::atan(corrected) * 360.0f / std::numbers::pi_v<float>, 20.0f, 150.0f);
}

} // namespace mesh_tools::viewer::parallax

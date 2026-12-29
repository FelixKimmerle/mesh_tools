#include "tracking_service.hpp"

#include <algorithm>
#include <chrono>
#include <exception>

namespace mesh_tools::viewer::tracking
{

TrackingService::~TrackingService()
{
    stop();
}

void TrackingService::start(const CameraConfig& config)
{
    if (m_thread.joinable() && config == m_config)
    {
        return;
    }
    stop();
    m_config = config;
    set_state(TrackingState::Starting, {});
    m_thread = std::jthread([this, config](const std::stop_token& stop) { run(stop, config); });
}

void TrackingService::stop()
{
    if (m_thread.joinable())
    {
        m_thread.request_stop();
        m_thread.join();
    }
    m_thread = {};
    const std::lock_guard lock(m_mutex);
    m_state = TrackingState::Off;
    m_text.clear();
    m_latest.reset();
}

void TrackingService::set_settings(const HeadTrackerSettings& settings)
{
    const std::lock_guard lock(m_mutex);
    m_settings = settings;
}

void TrackingService::set_wake(std::function<void()> wake)
{
    m_wake = std::move(wake);
}

TrackingState TrackingService::state() const
{
    const std::lock_guard lock(m_mutex);
    return m_state;
}

std::string TrackingService::error() const
{
    const std::lock_guard lock(m_mutex);
    return m_state == TrackingState::Failed ? m_text : std::string();
}

std::string TrackingService::camera_name() const
{
    const std::lock_guard lock(m_mutex);
    return m_state == TrackingState::Running ? m_text : std::string();
}

std::shared_ptr<const TrackingFrame> TrackingService::latest() const
{
    const std::lock_guard lock(m_mutex);
    return m_latest;
}

std::shared_ptr<const TrackingFrame> TrackingService::wait_for_frame(uint64_t after, double seconds) const
{
    std::unique_lock lock(m_mutex);
    m_changed.wait_for(lock, std::chrono::duration<double>(seconds),
                       [&] { return m_latest && m_latest->number > after; });
    return m_latest && m_latest->number > after ? m_latest : nullptr;
}

void TrackingService::set_state(TrackingState state, const std::string& text)
{
    {
        const std::lock_guard lock(m_mutex);
        m_state = state;
        m_text = text;
        if (state != TrackingState::Running)
        {
            m_latest.reset();
        }
    }
    if (m_wake)
    {
        m_wake();
    }
}

void TrackingService::run(const std::stop_token& stop, const CameraConfig& config)
{
    uint64_t number = 0;
    while (!stop.stop_requested())
    {
        try
        {
            const std::unique_ptr<CameraSource> camera = open_camera(config);
            HeadTracker tracker;
            set_state(TrackingState::Running, camera->description());
            double previous = 0.0, interval = 0.0, camera_interval = 0.0;
            while (!stop.stop_requested())
            {
                auto frame = std::make_shared<TrackingFrame>();
                if (!camera->read(frame->image, frame->time))
                {
                    continue;
                }
                HeadTrackerSettings settings;
                {
                    const std::lock_guard lock(m_mutex);
                    settings = m_settings;
                }
                const double start = steady_seconds();
                frame->people = tracker.update(frame->image, frame->time, settings);
                const double end = steady_seconds();
                frame->detections = tracker.detections();
                frame->searched = tracker.searched();
                frame->tracking_ms = static_cast<float>((end - start) * 1e3);
                frame->latency_ms = static_cast<float>((end - frame->time) * 1e3);
                if (previous > 0.0 && frame->time > previous)
                {
                    const double d = std::min(frame->time - previous, 1.0);
                    interval = interval > 0.0 ? interval + 0.1 * (d - interval) : d;
                    const double c = d / (1 + camera->skipped());
                    camera_interval = camera_interval > 0.0 ? camera_interval + 0.1 * (c - camera_interval) : c;
                }
                previous = frame->time;
                frame->fps = interval > 0.0 ? static_cast<float>(1.0 / interval) : 0.0f;
                frame->camera_interval_ms = static_cast<float>(1e3 * camera_interval);
                shrink_image(frame->image, 640, frame->preview);
                frame->number = ++number;
                {
                    const std::lock_guard lock(m_mutex);
                    m_latest = std::move(frame);
                }
                m_changed.notify_all();
                if (m_wake)
                {
                    m_wake();
                }
            }
        }
        catch (const std::exception& e)
        {
            // The camera is missing, busy or was unplugged: try again every second.
            set_state(TrackingState::Failed, e.what());
            std::unique_lock lock(m_mutex);
            std::condition_variable_any retry;
            retry.wait_for(lock, stop, std::chrono::seconds(1), [] { return false; });
        }
    }
}

} // namespace mesh_tools::viewer::tracking

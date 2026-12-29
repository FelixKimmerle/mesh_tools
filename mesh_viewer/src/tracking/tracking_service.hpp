#pragma once

#include "camera_source.hpp"
#include "head_tracker.hpp"

#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace mesh_tools::viewer::tracking
{

// What was seen in one camera image. Never changed once published.
struct TrackingFrame
{
    uint64_t number = 0;
    double time = 0.0; // when the image was taken (steady_seconds())
    Image image;
    Image preview; // smaller, for showing it
    std::vector<Person> people;
    std::vector<FaceBox> detections; // of the last search for faces
    bool searched = false;           // in this image
    float tracking_ms = 0.0f;        // time to find the heads (after decoding)
    float latency_ms = 0.0f;         // from taking the image to publishing this
    float fps = 0.0f;                // images per second, measured
    float camera_interval_ms = 0.0f; // between two images of the camera, also ones that were skipped; 0: not yet known
};

enum class TrackingState
{
    Off,
    Starting,
    Running,
    Failed, // see TrackingService::error(); tries again by itself
};

// Reads the camera and follows the heads on its own thread. The camera is only open between
// start() and stop().
class TrackingService
{
  public:
    TrackingService() = default;
    ~TrackingService();
    TrackingService(const TrackingService&) = delete;
    TrackingService& operator=(const TrackingService&) = delete;

    // Starts, or reopens the camera if its config changed. Main thread.
    void start(const CameraConfig& config);
    void stop();
    void set_settings(const HeadTrackerSettings& settings);
    // Called on the tracking thread for every new frame and change of state (to wake the user interface).
    void set_wake(std::function<void()> wake);

    TrackingState state() const;
    std::string error() const;
    std::string camera_name() const;                     // the open camera
    std::shared_ptr<const TrackingFrame> latest() const; // null: none yet
    // The next latest() is a new one: waits for it (tests).
    std::shared_ptr<const TrackingFrame> wait_for_frame(uint64_t after, double seconds) const;

  private:
    void run(const std::stop_token& stop, const CameraConfig& config);
    void set_state(TrackingState state, const std::string& text);

    CameraConfig m_config;
    std::function<void()> m_wake;
    mutable std::mutex m_mutex; // everything below
    mutable std::condition_variable_any m_changed;
    HeadTrackerSettings m_settings;
    TrackingState m_state = TrackingState::Off;
    std::string m_text; // the camera's name or the error
    std::shared_ptr<const TrackingFrame> m_latest;
    std::jthread m_thread; // last: it uses the others
};

} // namespace mesh_tools::viewer::tracking

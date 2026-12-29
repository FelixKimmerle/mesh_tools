#pragma once

#include "image.hpp"

#include <memory>
#include <string>
#include <vector>

namespace mesh_tools::viewer::tracking
{

struct CameraConfig
{
    // Empty: the first camera. Otherwise CameraInfo::id, or a recording (a directory of JPEG / PNG
    // images or a .mjpeg file, e.g. from `ffmpeg -i video.mp4 -q:v 2 video.mjpeg`), played in a loop.
    std::string source;
    int width = 1280;
    int height = 720;
    int fps = 30;
    // Cameras expose longer in the dark and then deliver fewer images per second. True: ask for the
    // full rate, with darker or noisier images (V4L2; the camera's own setting is restored after use).
    bool hold_frame_rate = true;
    int quarter_turns = 0; // the camera is mounted turned: turn its images clockwise by this many times 90 degrees

    bool operator==(const CameraConfig&) const = default;
};

struct CameraInfo
{
    std::string id;
    std::string name;
};

// Where images come from. Used by one thread.
class CameraSource
{
  public:
    virtual ~CameraSource() = default;
    // Waits (up to a fraction of a second) for the next image; older ones that piled up are skipped.
    // False: none yet, try again. Throws std::runtime_error when the camera is gone.
    // `time`: when it was taken, seconds on std::chrono::steady_clock.
    virtual bool read(Image& out, double& time) = 0;
    // Images that the camera took between the last two read() returned, and nobody saw.
    virtual int skipped() const
    {
        return 0;
    }
    // What was opened, for people ("IW-2000-1, 1280x720 MJPG, 30 Hz").
    virtual std::string description() const = 0;
};

std::vector<CameraInfo> list_cameras();
// Throws std::runtime_error with a message for the user (no camera, busy, no permission, ...).
// Call and use it on any one thread (but see init_cameras()).
std::unique_ptr<CameraSource> open_camera(const CameraConfig& config);
// Starts the platform's camera API; main thread, before the first use. Does nothing on Linux.
void init_cameras();

double steady_seconds();

} // namespace mesh_tools::viewer::tracking

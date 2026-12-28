#pragma once

#include "placement.hpp"
#include "scene_hands.hpp"

#include <Eigen/Dense>
#include <volk.h>

#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

namespace mesh_tools::viewer
{
class VulkanContext;
}

namespace mesh_tools::viewer::headset
{

// Why there is no session.
class HeadsetUnavailable : public std::runtime_error
{
  public:
    enum class Reason
    {
        NoRuntime,  // no OpenXR runtime installed / running: may come later
        NoHeadset,  // the runtime sees no headset: may come later
        Unsuitable, // cannot work with this device or runtime
    };
    HeadsetUnavailable(Reason why, const std::string& what) : std::runtime_error(what), reason(why)
    {
    }
    Reason reason;
};

// The headset or its runtime is gone. Connecting again may help.
class HeadsetLost : public std::runtime_error
{
  public:
    using std::runtime_error::runtime_error;
};

struct HeadsetInfo
{
    std::string runtime; // "WiVRn 26.11.0"
    std::string headset;
    uint32_t eye_width = 0, eye_height = 0; // of the pictures (0 without a session)
};

// An OpenXR runtime (Meta Quest: WiVRn on Linux, Meta Horizon Link on Windows; anything else with an
// OpenXR runtime) with a headset.
class HeadsetRuntime
{
  public:
    // May take seconds, if the runtime has to start: call it in the background. Throws HeadsetUnavailable.
    // Only one can exist at a time.
    static std::unique_ptr<HeadsetRuntime> find();
    ~HeadsetRuntime();
    HeadsetRuntime(const HeadsetRuntime&) = delete;
    HeadsetRuntime& operator=(const HeadsetRuntime&) = delete;

    // The runtime's messages in the terminal only if asked for (environment variable XR_LOADER_DEBUG).
    static void keep_quiet();

  private:
    friend class HeadsetSession;
    HeadsetRuntime();
    struct Impl;
    std::unique_ptr<Impl> m;
};

// What the headset wants drawn next.
struct HeadsetFrame
{
    double dt = 0.0;     // seconds since the last frame
    double period = 0.0; // seconds between two pictures of the headset
    bool draw = false;   // false: nobody sees it
    bool valid = false;  // head and eyes are tracked
    Eigen::Isometry3d head = Eigen::Isometry3d::Identity();
    std::array<EyeView, 2> eyes;
    std::array<HandState, 2> hands; // left, right
};

// Pictures for a headset, and its hands. Uses the application's Vulkan device, so it can start and end
// at any time.
//
//     session.poll();
//     if (auto frame = session.begin_frame())             // waits for the headset's rhythm
//         session.end_frame(*frame, eye_images, record);  // record: draws the two images
//
// All of it may throw: HeadsetLost when the connection breaks, std::runtime_error with another reason. Destroy the
// session then (HeadsetConnection does).
class HeadsetSession
{
  public:
    // `resolution`: size of the pictures relative to what the runtime recommends.
    // Throws HeadsetUnavailable (or std::runtime_error).
    HeadsetSession(const VulkanContext& ctx, std::unique_ptr<HeadsetRuntime> runtime, float resolution);
    ~HeadsetSession();
    HeadsetSession(const HeadsetSession&) = delete;
    HeadsetSession& operator=(const HeadsetSession&) = delete;

    const HeadsetInfo& info() const;
    // Another size of the pictures, between two frames.
    void set_resolution(float resolution);

    enum class State
    {
        Idle,    // connected, not in use (e.g. not worn)
        Visible, // drawn, but the hands belong to something else (the headset's own menu)
        Active,
        Lost,  // the connection ended: destroy the session, try again later
        Ended, // the user closed the application in the headset
    };
    State poll();         // handles what happened since the last call
    bool running() const; // the runtime wants frames (begin_frame() returns some)

    // Waits until the next frame should be made. Nothing while the session is idle.
    std::optional<HeadsetFrame> begin_frame();
    // `images`: R8G8B8A8_UNORM color images of info()'s size with display (sRGB) values and
    // TRANSFER_SRC usage, in SHADER_READ_ONLY_OPTIMAL after `record`.
    void end_frame(const HeadsetFrame& frame, const std::array<VkImage, 2>& images,
                   const std::function<void(VkCommandBuffer)>& record);

    void vibrate(int hand, float strength, float seconds);

  private:
    struct Impl;
    std::unique_ptr<Impl> m;
};

} // namespace mesh_tools::viewer::headset

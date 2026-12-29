#pragma once

#include "panel_view.hpp"
#include "picture_rates.hpp"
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
#include <vector>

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
    // Of the pictures (0 without a session): at most, and as the runtime recommends them.
    uint32_t eye_width = 0, eye_height = 0;
    uint32_t recommended_width = 0, recommended_height = 0;
    std::vector<float> rates; // pictures per second it can show (HeadsetSession::set_rate())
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
    double period = 0.0; // seconds there are for a picture (PictureRate::drawn())
    bool late = false;   // the headset had to show the last picture longer than that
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
//         session.end_frame(*frame, size, record);       // record: draws the two pictures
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

    // Pictures per second, as close to this as the headset can: see nearest_rate(). 0: as it likes. At any time.
    void set_rate(float wanted);
    PictureRate rate() const; // (headset: 0 before the first frame)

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
    // `record`: draws the pictures for both eyes into the headset's own images, color attachments of this format and
    // of info()'s size, whatever is in them. They are in COLOR_ATTACHMENT_OPTIMAL afterwards. Not called if
    // nobody would see it. `size`: the picture is the top left part of them. The views stay the same until
    // set_resolution().
    static constexpr VkFormat format = VK_FORMAT_R8G8B8A8_SRGB;
    using Targets = std::array<VkImageView, 2>;
    using Record = std::function<void(VkCommandBuffer, const Targets&)>;
    // Pictures of a part of the view, over the others and with an image of their own, at most as large as
    // info().recommended_width x recommended_height. With premultiplied alpha.
    struct Inset
    {
        PanelView view;
        Record record;
    };
    void end_frame(const HeadsetFrame& frame, VkExtent2D size, const Record& record, const Inset* inset = nullptr);

    // Of the last end_frame(): waiting for the GPU and for the headset's software, seconds.
    double waited() const;

    void vibrate(int hand, float strength, float seconds);

  private:
    struct Impl;
    std::unique_ptr<Impl> m;
};

} // namespace mesh_tools::viewer::headset

#pragma once

// A headset that is only pretended, for tests: an OpenXR runtime inside the test program. fake_headset.cpp defines
// the functions of the OpenXR loader, and the test program is linked without the real one (mesh_viewer_build.hpp):
// whatever headset or runtime this computer has, the tests never touch it.
//
// It does what a test says (fields below), and is strict: calls that the OpenXR specification does not allow are
// refused and listed in `complaints`.

#include "immersive/headset/scene_hands.hpp"
#include "vulkan/image_frame.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>
#define XR_USE_GRAPHICS_API_VULKAN
#include <volk.h>

#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{
class VulkanContext;
}

struct FakeHeadset
{
    // --- The runtime and the headset. Asked for by the search, which has a thread of its own.
    std::atomic<bool> installed{true}; // there is a runtime
    std::atomic<bool> connected{true}; // it sees a headset
    std::atomic<bool> vulkan{true};
    uint32_t least_vulkan_minor = 0;    // 1.x
    std::string gpu;                    // it is connected to: VkPhysicalDeviceProperties::deviceName (reset() keeps it)
    uint32_t width = 256, height = 272; // recommended, per eye
    bool srgb = true;                   // takes such images
    bool knows_floor = true;            // STAGE space
    bool worn = true;                   // put on as soon as there is a session
    double rate = 72.0;                 // pictures per second it pretends to show
    std::function<void()> wait;         // until the next one is due (empty: it never waits)
    std::vector<float> rates;           // that can be asked for; empty: it does not know that extension
    bool halves = false;                // it wants only every second picture, whatever the rate

    // --- The person, in the room
    Eigen::Isometry3d head = at(0.0, 1.6, 0.0);
    bool sees_room = true; // head and hands have valid poses
    std::array<mesh_tools::viewer::headset::HandState, 2> hands;

    // --- What the test wants to happen
    void change_state(XrSessionState state); // told with the next xrPollEvent
    void lose_instance();                    // the event that announces it
    // The next `times` calls of this function return `result`.
    void fail(const std::string& function, XrResult result, int times = 1);

    // --- What has happened
    std::vector<std::string> complaints;
    int sessions = 0; // so far
    int frames = 0;
    int pictures = 0; // of these frames with something to see
    int drawings = 0; // images that were drawn into (two for a picture)
    std::vector<float> requested_rates;
    // What was laid over the last picture, for each eye: a rectangle in the room, with its size in meters (0: nothing).
    struct Quad
    {
        Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
        Eigen::Vector2d size = Eigen::Vector2d::Zero();
    };
    std::array<Quad, 2> quads{};
    // The view of an eye, in the room.
    mesh_tools::viewer::headset::EyeView eye_view(int eye) const;
    std::array<float, 2> vibration{};
    // The last picture given to the headset (the part of the image it was told to show). Waits for the GPU.
    mesh_tools::viewer::RgbaImage picture(const mesh_tools::viewer::VulkanContext& ctx, int eye,
                                          bool over = false) const; // over: what was laid over it (or nothing)
    size_t open_objects() const;                                    // that nobody has destroyed yet

    // Everything as in the beginning.
    void reset();

    static Eigen::Isometry3d at(double x, double y, double z)
    {
        Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
        pose.translation() = Eigen::Vector3d(x, y, z);
        return pose;
    }
};

FakeHeadset& fake_headset();

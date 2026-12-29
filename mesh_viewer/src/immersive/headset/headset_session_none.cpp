// Instead of headset_session.cpp in builds without OpenXR (--no-vr): there is never a headset.
#include "headset_session.hpp"

namespace mesh_tools::viewer::headset
{

struct HeadsetRuntime::Impl
{
};

struct HeadsetSession::Impl
{
    HeadsetInfo info;
};

HeadsetRuntime::HeadsetRuntime() = default;
HeadsetRuntime::~HeadsetRuntime() = default;

void HeadsetRuntime::keep_quiet()
{
}

std::unique_ptr<HeadsetRuntime> HeadsetRuntime::find()
{
    throw HeadsetUnavailable(HeadsetUnavailable::Reason::Unsuitable,
                             "This mesh_viewer was built without VR (--no-vr).");
}

// (never called: a session needs a runtime)
HeadsetSession::HeadsetSession(const VulkanContext&, std::unique_ptr<HeadsetRuntime>, float)
    : m(std::make_unique<Impl>())
{
}
HeadsetSession::~HeadsetSession() = default;

const HeadsetInfo& HeadsetSession::info() const
{
    return m->info;
}

void HeadsetSession::set_resolution(float)
{
}

void HeadsetSession::set_rate(float)
{
}

PictureRate HeadsetSession::rate() const
{
    return {};
}

double HeadsetSession::waited() const
{
    return 0.0;
}

HeadsetSession::State HeadsetSession::poll()
{
    return State::Lost;
}

bool HeadsetSession::running() const
{
    return false;
}

std::optional<HeadsetFrame> HeadsetSession::begin_frame()
{
    return std::nullopt;
}

void HeadsetSession::end_frame(const HeadsetFrame&, VkExtent2D,
                               const std::function<void(VkCommandBuffer, const Targets&)>&)
{
}

void HeadsetSession::vibrate(int, float, float)
{
}

} // namespace mesh_tools::viewer::headset

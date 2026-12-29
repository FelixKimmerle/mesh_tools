#pragma once

#include "headset_session.hpp"

#include <chrono>
#include <exception>
#include <future>
#include <memory>
#include <string>

namespace mesh_tools::viewer
{
class VulkanContext;
}

namespace mesh_tools::viewer::headset
{

// The headset as something that comes and goes: while VR is switched on, looks for one until there is a
// HeadsetSession, notices when it is gone, says why, and looks again.
class HeadsetConnection
{
  public:
    explicit HeadsetConnection(const VulkanContext& ctx,
                               std::chrono::milliseconds retry_after = std::chrono::seconds(2));
    ~HeadsetConnection();
    HeadsetConnection(const HeadsetConnection&) = delete;
    HeadsetConnection& operator=(const HeadsetConnection&) = delete;

    // Switched on. Also goes off by itself: when the user ends the application in the headset, when this
    // computer cannot work with it, and when it fails again and again (then problem() says why).
    bool wanted() const
    {
        return m_wanted;
    }
    void set_wanted(bool wanted); // connects and disconnects in update()

    enum class Change
    {
        None,
        Connected,    // there is a session
        Disconnected, // there is none any more
        State,        // the headset was put on, taken off, ...
        Problem,      // no session, and a new reason why
    };
    // Once per loop. `resolution`: for a new session.
    Change update(float resolution);

    HeadsetSession* session() const
    {
        return m_session.get();
    }
    HeadsetSession::State state() const
    {
        return m_state;
    }
    // Something went wrong while the session was used: ends it, and tries again later.
    void failed(const std::exception& error);

    // Why there is no headset, or no longer. For the user.
    const std::string& problem() const
    {
        return m_problem;
    }

  private:
    using Clock = std::chrono::steady_clock;

    void connect();
    void look_for_headset();
    void report(const std::string& problem);

    const VulkanContext& m_ctx;
    std::chrono::milliseconds m_retry_after;
    bool m_wanted = false;
    std::future<std::unique_ptr<HeadsetRuntime>> m_search;
    Clock::time_point m_next_search{};
    std::unique_ptr<HeadsetSession> m_session;
    float m_resolution = 1.0f;
    HeadsetSession::State m_state = HeadsetSession::State::Idle;
    Clock::time_point m_connected_at{};
    int m_errors = 0; // one soon after the other
    std::string m_problem;
};

} // namespace mesh_tools::viewer::headset

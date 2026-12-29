#include "headset_connection.hpp"

#include "app/viewer_log.hpp"

#include <format>
#include <thread>
#include <utility>

namespace mesh_tools::viewer::headset
{

namespace
{
constexpr int most_errors = 3;
constexpr auto soon = std::chrono::seconds(30);
} // namespace

HeadsetConnection::HeadsetConnection(const VulkanContext& ctx, std::chrono::milliseconds retry_after)
    : m_ctx(ctx), m_retry_after(retry_after)
{
}

HeadsetConnection::~HeadsetConnection()
{
    m_session.reset();
    if (m_search.valid()) // not while the program ends around it, but do not hang either
    {
        m_search.wait_for(std::chrono::seconds(2));
    }
}

void HeadsetConnection::set_wanted(bool wanted)
{
    if (wanted && !m_wanted)
    {
        m_problem.clear();
        m_errors = 0;
        m_next_search = {};
        HeadsetRuntime::keep_quiet();
        viewer_log.info("VR: looking for a headset");
    }
    m_wanted = wanted;
}

void HeadsetConnection::report(const std::string& problem)
{
    if (problem != m_problem) // (not with every attempt)
    {
        viewer_log.warning("VR: {}", problem);
        m_problem = problem;
    }
}

void HeadsetConnection::failed(const std::exception& error)
{
    const bool ran = m_session != nullptr, quickly = ran && Clock::now() - m_connected_at < soon;
    m_session.reset();
    m_state = HeadsetSession::State::Idle;
    m_next_search = Clock::now() + m_retry_after;
    if (const auto* unavailable = dynamic_cast<const HeadsetUnavailable*>(&error))
    {
        m_wanted = unavailable->reason != HeadsetUnavailable::Reason::Unsuitable; // (else it stays like that)
        report(error.what());
    }
    else if (dynamic_cast<const HeadsetLost*>(&error))
    {
        report(error.what());
    }
    else if (!ran) // (not ready yet?)
    {
        report(std::format("VR could not start: {}", error.what()));
    }
    else // not the headset's fault, or not known: it may happen every time
    {
        m_errors = quickly ? m_errors + 1 : 1;
        m_wanted = m_errors < most_errors;
        report(m_wanted ? std::format("VR stopped because of an error: {}", error.what())
                        : std::format("VR was switched off after {} errors: {}", m_errors, error.what()));
    }
}

void HeadsetConnection::connect()
{
    m_session = std::make_unique<HeadsetSession>(m_ctx, m_search.get(), m_resolution);
    m_state = HeadsetSession::State::Idle;
    m_connected_at = Clock::now();
    m_problem.clear();
    const HeadsetInfo& info = m_session->info();
    viewer_log.info("VR: connected to {} ({}), {}x{} per eye", info.headset, info.runtime, info.eye_width,
                    info.eye_height);
}

void HeadsetConnection::look_for_headset()
{
    // On its own thread, which nobody waits for: a runtime may take its time to start.
    std::packaged_task<std::unique_ptr<HeadsetRuntime>()> task(&HeadsetRuntime::find);
    m_search = task.get_future();
    std::thread(std::move(task)).detach();
}

HeadsetConnection::Change HeadsetConnection::update(float resolution)
{
    m_resolution = resolution;
    const bool found = m_search.valid() && m_search.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
    if (!m_wanted)
    {
        if (found)
        {
            m_search = {}; // too late
        }
        if (!m_session)
        {
            return Change::None;
        }
        m_session.reset();
        m_state = HeadsetSession::State::Idle;
        viewer_log.info("VR: off");
        return Change::Disconnected;
    }
    if (m_session)
    {
        const HeadsetSession::State before = m_state;
        try
        {
            m_state = m_session->poll();
            if (m_state == HeadsetSession::State::Lost)
            {
                throw HeadsetLost("The connection to the headset was lost.");
            }
        }
        catch (const std::exception& e)
        {
            failed(e);
            return Change::Disconnected;
        }
        if (m_state == HeadsetSession::State::Ended) // closed in the headset
        {
            m_wanted = false;
            return update(resolution);
        }
        return m_state == before ? Change::None : Change::State;
    }
    if (found)
    {
        const std::string before = m_problem;
        const bool wanted = m_wanted;
        try
        {
            connect();
            return Change::Connected;
        }
        catch (const std::exception& e)
        {
            failed(e);
        }
        return m_problem != before || m_wanted != wanted ? Change::Problem : Change::None;
    }
    if (!m_search.valid() && Clock::now() >= m_next_search)
    {
        look_for_headset();
    }
    return Change::None;
}

} // namespace mesh_tools::viewer::headset

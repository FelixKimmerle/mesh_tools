#include "head_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace mesh_tools::viewer::tracking
{

namespace
{
constexpr double remember_seconds = 2.0; // somebody lost for less keeps their id
constexpr float presence_new = 2.0f;     // logits of the landmark network: a new face must be clear
constexpr float presence_known = 0.0f;
constexpr float same_head_distance = 150.0f; // mm between the eyes of two heads: at least this

bool same_face(const Region& a, const Region& b)
{
    return (a.center - b.center).norm() < 0.35f * std::max(a.size, b.size);
}
} // namespace

void HeadTracker::reset()
{
    m_people.clear();
    m_detections.clear();
    m_last_search = -1e9;
}

bool HeadTracker::follow(const Image& image, Person& person, float min_presence, const HeadTrackerSettings& settings)
{
    m_models.fit_mesh(image, person.region, person.mesh);
    if (person.mesh.presence < min_presence)
    {
        return false;
    }
    const auto camera =
        CameraIntrinsics::from_fov(image.width, image.height, settings.camera_fov * std::numbers::pi_v<float> / 180.0f);
    // the canonical face's eyes are 63 mm apart
    const auto pose = fit_head_pose(person.mesh, m_models.canonical_face(), settings.eye_distance / 63.0f, camera);
    // A pose no viewer can have is a wrong fit: too near, too far, looking away, landmarks that do
    // not form a face, hardly anything of it in the image.
    if (!pose || pose->eyes.z() < 100.0f || pose->eyes.z() > 10000.0f || pose->facing().z() > 0.0f ||
        pose->error > 0.12f || pose->visible < 0.15f)
    {
        return false;
    }
    person.pose = *pose;
    return true;
}

void HeadTracker::search(const Image& image, double time, const HeadTrackerSettings& settings)
{
    m_detections = m_models.detect(image, settings.detector_size);
    m_searched = true;
    m_last_search = time;
    for (const FaceBox& face : m_detections)
    {
        const Region region = face.region();
        const auto visible = std::count_if(m_people.begin(), m_people.end(), [](const Person& p) { return p.visible; });
        if (visible >= settings.max_people)
        {
            break;
        }
        if (std::any_of(m_people.begin(), m_people.end(),
                        [&](const Person& p) { return p.visible && same_face(p.region, region); }))
        {
            continue;
        }
        Person person;
        person.region = region;
        if (!follow(image, person, presence_new, settings))
        {
            continue; // e.g. a face printed on something
        }
        // once more, centered on the landmarks: the detector's box is rough
        person.region = person.mesh.region();
        if (!follow(image, person, presence_new, settings))
        {
            continue;
        }
        const auto distance = [&](const Person& p) { return (p.pose.eyes - person.pose.eyes).norm(); };
        Person* known = nullptr;
        // Too close to somebody to be another head: their landmarks have come off the face (a quick
        // move); this one is right if it looks more like a face.
        const auto same = std::find_if(m_people.begin(), m_people.end(),
                                       [&](const Person& p) { return p.visible && distance(p) < same_head_distance; });
        if (same != m_people.end())
        {
            if (person.mesh.presence < same->mesh.presence)
            {
                continue;
            }
            known = &*same;
        }
        // Somebody who was lost a moment ago, near the same place?
        for (Person& p : m_people)
        {
            const float reach = 300.0f + 1000.0f * static_cast<float>(time - p.last_seen); // mm
            if (same == m_people.end() && !p.visible && distance(p) < reach &&
                (!known || distance(p) < distance(*known)))
            {
                known = &p;
            }
        }
        // The only one there was, gone, and now the only one there is: the same person, wherever.
        if (!known && m_people.size() == 1 && !m_people.front().visible)
        {
            known = &m_people.front();
        }
        person.id = known ? known->id : m_next_id++;
        person.first_seen = known ? known->first_seen : time;
        person.last_seen = time;
        if (known)
        {
            *known = person;
        }
        else
        {
            m_people.push_back(person);
        }
    }
}

const std::vector<Person>& HeadTracker::update(const Image& image, double time, const HeadTrackerSettings& settings)
{
    m_searched = false;
    std::erase_if(m_people, [&](const Person& p) {
        return time - p.last_seen > remember_seconds || time < p.last_seen; // (a restarted recording)
    });
    if (time < m_last_search)
    {
        m_last_search = -1e9;
    }
    for (Person& p : m_people)
    {
        if (!p.visible)
        {
            continue;
        }
        const Region expected = p.mesh.region();
        // (barely moving: keep the region's size, which would only add noise)
        const float change = expected.size / p.region.size;
        p.region = {expected.center, change > 0.95f && change < 1.05f ? p.region.size : expected.size, expected.roll};
        Person next = p;
        p.visible = follow(image, next, presence_known, settings);
        if (p.visible)
        {
            next.visible = true;
            next.last_seen = time;
            p = next;
        }
    }
    // Two regions that slid onto the same face: the older one stays.
    for (size_t i = 0; i < m_people.size(); ++i)
    {
        for (size_t j = m_people.size(); j-- > i + 1;)
        {
            if (m_people[i].visible && m_people[j].visible && same_face(m_people[i].region, m_people[j].region))
            {
                m_people.erase(m_people.begin() + static_cast<std::ptrdiff_t>(j));
            }
        }
    }
    const bool all_visible =
        !m_people.empty() && std::all_of(m_people.begin(), m_people.end(), [](const Person& p) { return p.visible; });
    if (!all_visible || time - m_last_search >= settings.detection_interval)
    {
        search(image, time, settings);
    }
    return m_people;
}

} // namespace mesh_tools::viewer::tracking

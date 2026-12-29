#pragma once

#include "face_models.hpp"
#include "head_pose.hpp"

#include <vector>

namespace mesh_tools::viewer::tracking
{

struct HeadTrackerSettings
{
    float camera_fov = 64.0f;        // degrees, along the longer side of the image
    float eye_distance = 63.0f;      // mm between the pupils: scales all distances
    int max_people = 4;              // heads followed at the same time (about 3 ms per head and image)
    int detector_size = 640;         // pixels of the longer side the detector looks at
    float detection_interval = 0.4f; // seconds between searches for new faces while somebody is tracked

    bool operator==(const HeadTrackerSettings&) const = default;
};

// Somebody in front of the camera.
struct Person
{
    int id = 0; // stays the same while the person is in view (and for a moment after)
    HeadPose pose;
    FaceMesh mesh;
    Region region;           // where the landmarks were looked for
    bool visible = true;     // false: lost in this image, `pose` is the last one known
    double last_seen = 0.0;  // time of the last image with the person
    double first_seen = 0.0; // the person's age decides between several viewers
};

// Follows the heads of everybody in front of the camera through its images: the detector finds new
// faces now and then, from there on the landmarks of one image say where to look in the next one.
class HeadTracker
{
  public:
    explicit HeadTracker(nn::Simd simd = nn::Simd::Best) : m_models(simd)
    {
    }

    // The people after this image (visible ones and those lost a moment ago). `time`: seconds.
    const std::vector<Person>& update(const Image& image, double time, const HeadTrackerSettings& settings);
    void reset();

    FaceModels& models()
    {
        return m_models;
    }
    // Faces of the last search (debug view; also the ones that turned out not to be faces).
    const std::vector<FaceBox>& detections() const
    {
        return m_detections;
    }
    bool searched() const // the detector ran on the last image
    {
        return m_searched;
    }

  private:
    // Landmarks and pose of the face in `person.region`; false if there is none.
    bool follow(const Image& image, Person& person, float min_presence, const HeadTrackerSettings& settings);
    void search(const Image& image, double time, const HeadTrackerSettings& settings);

    FaceModels m_models;
    std::vector<Person> m_people;
    std::vector<FaceBox> m_detections;
    double m_last_search = -1e9;
    bool m_searched = false;
    int m_next_id = 1;
};

} // namespace mesh_tools::viewer::tracking

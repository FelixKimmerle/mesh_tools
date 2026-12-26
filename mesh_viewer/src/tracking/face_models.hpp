#pragma once

#include "image.hpp"
#include "nn.hpp"

#include <Eigen/Dense>

#include <array>
#include <memory>
#include <vector>

namespace mesh_tools::viewer::tracking
{

// The two networks that find faces (models/convert_face_models.py says where they come from) and
// the shape of an average face in millimeters.

// Landmarks of the face mesh (MediaPipe's 468 points; left / right as in the image of a camera that
// does not mirror: the person's right eye is the left one).
inline constexpr int face_point_count = 468;
inline constexpr std::array<int, 2> left_eye_corners = {33, 133};
inline constexpr std::array<int, 2> right_eye_corners = {362, 263};

// A face found in a whole image.
struct FaceBox
{
    float score = 0.0f;       // 0 .. 1
    Eigen::Vector2f min, max; // pixels
    std::array<Eigen::Vector2f, 5>
        points; // left eye, right eye, nose tip, left / right corner of the mouth (image sides)

    // Where to look for the landmarks.
    Region region() const;
};

// The landmarks of one face.
struct FaceMesh
{
    // x, y in pixels, z (away from the camera) at the same scale, relative to the head.
    Eigen::Matrix3Xf points{3, face_point_count};
    float presence = 0.0f; // > 0: there is a face (the network's logit; clear cases are beyond +-5)

    // Where the face will be in the next image.
    Region region() const;
};

class FaceModels
{
  public:
    explicit FaceModels(nn::Simd simd = nn::Simd::Best);

    // All faces in the image, best first. `size`: the image's longer side is scaled to this many
    // pixels first (faces from about 10 pixels are found, the time grows with the square).
    std::vector<FaceBox> detect(const Image& image, int size = 640, float min_score = 0.5f);
    // The face in a region.
    void fit_mesh(const Image& image, const Region& region, FaceMesh& out);

    // The average face, mm: x right, y down, z away from the camera, for a face looking at it. The
    // origin lies inside of the head between the ears.
    const Eigen::Matrix3Xf& canonical_face() const
    {
        return m_canonical;
    }
    const char* simd_name() const
    {
        return m_detector->simd_name();
    }
    // The raw networks (tests).
    nn::Network& detector()
    {
        return *m_detector;
    }
    nn::Network& mesh_network()
    {
        return *m_mesh;
    }

  private:
    std::unique_ptr<nn::Network> m_detector;
    std::unique_ptr<nn::Network> m_mesh;
    Eigen::Matrix3Xf m_canonical;
    Resampler m_resampler;
};

} // namespace mesh_tools::viewer::tracking

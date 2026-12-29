#pragma once

#include "face_models.hpp"

#include <Eigen/Dense>

#include <optional>

namespace mesh_tools::viewer::tracking
{

// A pinhole camera, in pixels of its images.
struct CameraIntrinsics
{
    float focal_length = 1000.0f;
    Eigen::Vector2f center = Eigen::Vector2f::Zero(); // of the image
    Eigen::Vector2f size = Eigen::Vector2f::Zero();

    // `fov`: along the longer side of the image (webcam data sheets give the diagonal), radians.
    static CameraIntrinsics from_fov(int width, int height, float fov);

    Eigen::Vector2f project(const Eigen::Vector3f& p) const
    {
        return p.head<2>() / p.z() * focal_length + center;
    }
};

// Where a head is, in millimeters in the camera's frame: x right (in the image), y down, z forward.
struct HeadPose
{
    Eigen::Matrix3f rotation = Eigen::Matrix3f::Identity(); // canonical face -> camera
    Eigen::Vector3f translation = Eigen::Vector3f::Zero();
    Eigen::Vector3f eyes = Eigen::Vector3f::Zero(); // the point between the eyes
    float error = 0.0f;   // of the fit: RMS distance of the landmarks, as a fraction of the face
    float visible = 1.0f; // fraction of the landmarks inside of the image

    // The direction the face looks (unit vector; a face looking into the camera: 0, 0, -1).
    Eigen::Vector3f facing() const
    {
        return -rotation.col(2);
    }
};

// The rigid pose of the canonical face (scaled by `scale`: heads differ a little) that puts its
// landmarks where the network found them. Mostly the upper half of the face decides, which moves
// little when talking, and only landmarks inside of the image: the network guesses the others.
std::optional<HeadPose> fit_head_pose(const FaceMesh& mesh, const Eigen::Matrix3Xf& canonical_face, float scale,
                                      const CameraIntrinsics& camera);

} // namespace mesh_tools::viewer::tracking

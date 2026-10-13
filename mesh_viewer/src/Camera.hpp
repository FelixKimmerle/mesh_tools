#pragma once
#include <Eigen/Dense>
#include <cmath>
#include <algorithm>

class Camera {
public:
    Eigen::Vector3f target = {0.0f, 0.0f, 0.0f};
    Eigen::Vector3f up = {0.0f, 1.0f, 0.0f};
    
    // Orbital Controls
    float distance = 4.0f;
    float yaw = 0.0f;       // Horizontal rotation
    float pitch = 0.5f;     // Vertical rotation

    float fovY = 45.0f * (3.1415926535f / 180.0f);
    float zNear = 0.1f;
    float zFar = 100.0f;

    Eigen::Matrix4f GetViewProjectionMatrix(float aspect) {
        // 1. Calculate Cartesian position from spherical coordinates
        Eigen::Vector3f position;
        position.x() = target.x() + distance * std::cos(pitch) * std::sin(yaw);
        position.y() = target.y() + distance * std::sin(pitch);
        position.z() = target.z() + distance * std::cos(pitch) * std::cos(yaw);

        // 2. View Matrix (LookAt)
        Eigen::Vector3f f = (target - position).normalized();
        Eigen::Vector3f u = up.normalized();
        Eigen::Vector3f s = f.cross(u).normalized();
        u = s.cross(f);

        Eigen::Matrix4f view = Eigen::Matrix4f::Identity();
        view(0,0) = s.x(); view(0,1) = s.y(); view(0,2) = s.z(); view(0,3) = -s.dot(position);
        view(1,0) = u.x(); view(1,1) = u.y(); view(1,2) = u.z(); view(1,3) = -u.dot(position);
        view(2,0) = -f.x(); view(2,1) = -f.y(); view(2,2) = -f.z(); view(2,3) = f.dot(position);

        // 3. Projection Matrix
        Eigen::Matrix4f proj = Eigen::Matrix4f::Zero();
        float tanHalfFovy = std::tan(fovY / 2.0f);
        proj(0,0) = 1.0f / (aspect * tanHalfFovy);
        proj(1,1) = -1.0f / (tanHalfFovy); // Vulkan Y-flip
        proj(2,2) = zFar / (zNear - zFar);
        proj(3,2) = -1.0f;
        proj(2,3) = -(zFar * zNear) / (zFar - zNear);

        return proj * view;
    }
};
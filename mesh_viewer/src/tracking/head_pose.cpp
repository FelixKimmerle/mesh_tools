#include "head_pose.hpp"

#include <Eigen/SVD>

#include <algorithm>
#include <cmath>

namespace mesh_tools::viewer::tracking
{

CameraIntrinsics CameraIntrinsics::from_fov(int width, int height, float fov)
{
    CameraIntrinsics c;
    c.size = {float(width), float(height)};
    c.center = 0.5f * c.size;
    c.focal_length = 0.5f * c.size.maxCoeff() / std::tan(0.5f * std::clamp(fov, 0.1f, 3.0f));
    return c;
}

std::optional<HeadPose> fit_head_pose(const FaceMesh& mesh, const Eigen::Matrix3Xf& canonical_face, float scale,
                                      const CameraIntrinsics& camera)
{
    const Eigen::Index n = mesh.points.cols();
    if (canonical_face.cols() != n || !mesh.points.allFinite())
    {
        return std::nullopt;
    }
    const Eigen::Matrix3Xd model = canonical_face.cast<double>() * double(scale);
    const Eigen::Matrix3Xd seen = mesh.points.cast<double>();

    // How much each landmark counts. y > 15 mm: below the tip of the nose (lips, jaw).
    Eigen::VectorXd weight(n);
    int inside = 0;
    for (Eigen::Index i = 0; i < n; ++i)
    {
        const auto p = seen.col(i).head<2>();
        const bool in_image = p.x() >= 0 && p.y() >= 0 && p.x() < camera.size.x() && p.y() < camera.size.y();
        inside += in_image;
        weight[i] = (canonical_face(1, i) < 15.0f ? 1.0 : 0.1) * (in_image ? 1.0 : 0.01);
    }
    const double total = weight.sum();

    // Start: the best similarity transform between the model and the network's own 3D points. It does
    // not need a guess and is close already (it only ignores the perspective).
    const Eigen::Vector3d model_mean = model * weight / total, seen_mean = seen * weight / total;
    const Eigen::Matrix3Xd a = model.colwise() - model_mean, b = seen.colwise() - seen_mean;
    const Eigen::Matrix3d covariance = b * weight.asDiagonal() * a.transpose();
    const Eigen::JacobiSVD<Eigen::Matrix3d> svd(covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Vector3d sign(1, 1, (svd.matrixU() * svd.matrixV().transpose()).determinant() < 0 ? -1 : 1);
    Eigen::Matrix3d R = svd.matrixU() * sign.asDiagonal() * svd.matrixV().transpose();
    const double pixels_per_mm =
        svd.singularValues().dot(sign) / (a.array().square().matrix() * weight).sum(); // (Umeyama)
    if (!(pixels_per_mm > 1e-6))
    {
        return std::nullopt;
    }
    const double f = camera.focal_length;
    const Eigen::Vector2d c = camera.center.cast<double>();
    Eigen::Vector3d t;
    t.z() = f / pixels_per_mm;
    t.head<2>() = (seen_mean.head<2>() - c) / pixels_per_mm;
    t -= R * model_mean;

    // Then the smallest reprojection error (Levenberg-Marquardt, six unknowns).
    const auto cost_of = [&](const Eigen::Matrix3d& rotation, const Eigen::Vector3d& translation) {
        double cost = 0.0;
        for (Eigen::Index i = 0; i < n; ++i)
        {
            const Eigen::Vector3d p = rotation * model.col(i) + translation;
            if (p.z() < 1.0)
            {
                return 1e300;
            }
            cost += weight[i] * (p.head<2>() * (f / p.z()) + c - seen.col(i).head<2>()).squaredNorm();
        }
        return cost;
    };
    double cost = cost_of(R, t);
    double damping = 1e-3;
    for (int iteration = 0; iteration < 20 && damping < 1e6; ++iteration)
    {
        Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> g = Eigen::Matrix<double, 6, 1>::Zero();
        for (Eigen::Index i = 0; i < n; ++i)
        {
            const Eigen::Vector3d r = R * model.col(i), p = r + t;
            const double iz = f / p.z(), x = p.x() / p.z(), y = p.y() / p.z();
            const Eigen::Vector2d residual = Eigen::Vector2d(x, y) * f + c - seen.col(i).head<2>();
            Eigen::Matrix<double, 2, 6> J; // rotation (about the camera's axes), translation
            J.col(3) << iz, 0;
            J.col(4) << 0, iz;
            J.col(5) << -x * iz, -y * iz;
            J.col(0) = J.col(4) * -r.z() + J.col(5) * r.y();
            J.col(1) = J.col(3) * r.z() - J.col(5) * r.x();
            J.col(2) = J.col(3) * -r.y() + J.col(4) * r.x();
            H.noalias() += weight[i] * J.transpose() * J;
            g.noalias() += weight[i] * J.transpose() * residual;
        }
        Eigen::Matrix<double, 6, 6> damped = H;
        damped.diagonal() *= 1.0 + damping;
        const Eigen::Matrix<double, 6, 1> step = damped.ldlt().solve(-g);
        if (!step.allFinite())
        {
            break;
        }
        const double angle = step.head<3>().norm();
        const Eigen::Matrix3d turned =
            angle > 0 ? Eigen::Matrix3d(Eigen::AngleAxisd(angle, step.head<3>() / angle) * R) : R;
        const Eigen::Vector3d moved = t + step.tail<3>();
        const double new_cost = cost_of(turned, moved);
        if (new_cost < cost)
        {
            const bool done = cost - new_cost < 1e-7 * cost;
            R = turned;
            t = moved;
            cost = new_cost;
            damping *= 0.1;
            if (done)
            {
                break;
            }
        }
        else
        {
            damping *= 10.0;
        }
    }
    if (!(cost < 1e299))
    {
        return std::nullopt;
    }

    HeadPose out;
    out.rotation = R.cast<float>();
    out.translation = t.cast<float>();
    const Eigen::Vector3d eyes = 0.25 * (model.col(left_eye_corners[0]) + model.col(left_eye_corners[1]) +
                                         model.col(right_eye_corners[0]) + model.col(right_eye_corners[1]));
    out.eyes = (R * eyes + t).cast<float>();
    out.error = static_cast<float>(std::sqrt(cost / total) / (150.0 * f / std::max(t.z(), 1.0))); // face: ~150 mm
    out.visible = float(inside) / float(n);
    return out;
}

} // namespace mesh_tools::viewer::tracking

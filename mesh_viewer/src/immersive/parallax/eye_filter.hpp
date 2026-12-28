#pragma once

#include <Eigen/Dense>

namespace mesh_tools::viewer::parallax
{

// Smooths and predicts the position of a viewer's eyes: a Kalman filter for motion with constant
// velocity, per axis. The camera measures sideways positions much better than the distance, and
// both worse the farther away the viewer is; the filter's noise model follows that.
//
// Predicting makes up for the delay between the camera's image and the light of the display. It
// amplifies noise, so it only sets in once the head moves faster than the noise could explain.
class EyeFilter
{
  public:
    // `smoothing`: 1 = tuned on recordings (30 Hz webcam); 0 = off (the measurement itself).
    void add(const Eigen::Vector3f& position, double time, float smoothing);
    // Where the eyes are at `time` (at most 0.2 s after the last measurement).
    Eigen::Vector3f predict(double time) const;

    void reset()
    {
        m_valid = false;
    }
    bool valid() const
    {
        return m_valid;
    }
    double time() const
    {
        return m_time;
    }
    const Eigen::Vector3f& position() const
    {
        return m_position;
    }
    // The part of the velocity that is certain, mm/s.
    Eigen::Vector3f velocity() const;

  private:
    bool m_valid = false;
    double m_time = 0.0;
    Eigen::Vector3f m_position = Eigen::Vector3f::Zero();
    Eigen::Vector3f m_velocity = Eigen::Vector3f::Zero();
    // Covariance per axis: position, position / velocity, velocity.
    Eigen::Array3f m_pp, m_pv, m_vv;
};

} // namespace mesh_tools::viewer::parallax

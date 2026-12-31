#pragma once

#include "eye_filter.hpp"
#include "parallax_settings.hpp"
#include "room.hpp"
#include "tracking/tracking_service.hpp"

#include <Eigen/Dense>

#include <map>
#include <memory>
#include <optional>
#include <vector>

namespace mesh_tools::viewer::parallax
{

// Somebody in front of the displays.
struct Viewer
{
    int id = 0;
    bool visible = false;      // in the last camera image
    float lost_seconds = 0.0f; // not seen for that long
    Eigen::Vector3f eyes;      // room, mm, now (filtered and predicted)
    Eigen::Vector3f facing;    // room, unit vector
    Eigen::Vector3f across;    // room, unit vector from the left eye to the right one
};

// The parallax view: turns what the camera sees into the eye position each display draws for.
// Display 0 is the main one, 1.. are ParallaxSettings::outputs.
class ParallaxController
{
  public:
    ParallaxSettings settings; // changed by the user interface; used from the next update() on
    // The main display (its size and the origin of the room; the application knows it).
    DisplayPose main_display;

    bool enabled() const
    {
        return m_enabled;
    }
    void set_enabled(bool enabled); // opens / closes the camera
    // The mode is on or still blending back to the usual view.
    bool showing() const
    {
        return m_enabled || m_amount > 0.0f;
    }
    // 0: the usual view, 1: the parallax view.
    float amount() const;

    // Once per frame, before drawing. `now`: tracking::steady_seconds(), `dt`: since the last call.
    void update(double now, float dt);
    // The picture is changing: keep drawing (render on demand).
    bool moving() const
    {
        return m_moving;
    }

    // The window of a view of the main display. Blended with the camera's usual view.
    WindowView main_window(const Camera& camera, const ViewRect& rect) const;
    // The camera of a view that fills output `index`; `main` as drawn (with its window).
    Camera output_camera(size_t index, const Camera& main, const ViewRect& main_rect) const;

    // The eye display `display` draws for (room, mm), and whose it is (0: nobody's).
    const Eigen::Vector3f& eye(size_t display) const
    {
        return m_displays[display].eye;
    }
    // From their left eye to the right one, in the frame of the display (unit vector; to the right for nobody).
    Eigen::Vector3f across(size_t display) const;
    int viewer_of(size_t display) const
    {
        return display < m_displays.size() ? m_displays[display].viewer : 0;
    }
    // How far the eyes that the main display draws for are in front of it (mm), as the camera sees it. Nobody there
    // (for longer than ParallaxSettings::hold_seconds): nullopt.
    std::optional<float> seen_distance() const;
    const std::vector<Viewer>& viewers() const
    {
        return m_viewers;
    }
    void pin(size_t display, int viewer);

    // Makes the current position of the viewer the resting position.
    void set_rest_here();
    // Calibration of the camera's direction: the viewer's eyes are straight ahead of the camera, on
    // its height, now.
    void aim_camera_here();
    // Calibration of the camera's field of view: the viewer's eyes are this far from the camera (mm).
    void set_distance_here(float distance);

    // A fixed eye position instead of the camera (screenshots, tests), room, mm.
    std::optional<Eigen::Vector3f> fixed_eye;

    tracking::TrackingService& tracking()
    {
        return m_tracking;
    }
    const tracking::TrackingService& tracking() const
    {
        return m_tracking;
    }
    const std::shared_ptr<const tracking::TrackingFrame>& frame() const // the last one used
    {
        return m_frame;
    }

  private:
    struct DisplayState
    {
        int viewer = 0;
        int pinned = 0;
        Eigen::Vector3f eye = Eigen::Vector3f::Zero();    // drawn
        Eigen::Vector3f offset = Eigen::Vector3f::Zero(); // drawn - wanted, fades out
        Eigen::Vector3f across = Eigen::Vector3f::UnitX(); // room
        float fade_seconds = 0.025f;
        bool valid = false;
        double seen = -1e9; // last time there was somebody
        bool resting = true;
    };

    void take_frame(const tracking::TrackingFrame& frame);
    int choose(const DisplayState& state, ViewerChoice choice, const DisplayPose& display) const;
    void follow(DisplayState& state, ViewerChoice choice, const DisplayPose& display, double now, float dt,
                bool new_frame);
    WindowEffect effect() const;

    tracking::TrackingService m_tracking;
    bool m_enabled = false;
    float m_amount = 0.0f; // linear in time
    bool m_moving = false;
    std::shared_ptr<const tracking::TrackingFrame> m_frame;
    std::map<int, EyeFilter> m_filters; // per person
    std::vector<Viewer> m_viewers;
    std::vector<DisplayState> m_displays{1};
};

} // namespace mesh_tools::viewer::parallax

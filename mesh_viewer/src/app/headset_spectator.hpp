#pragma once

#include "immersive/headset/headset_session.hpp"
#include "immersive/headset/headset_settings.hpp"
#include "immersive/headset/placement.hpp"
#include "render/camera.hpp"
#include "render/view.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <optional>
#include <utility>
#include <vector>

namespace mesh_tools::viewer
{

// The cameras of the window's 3D views while somebody wears the headset, for those who watch: through the
// person's eyes, or from beside them (HeadsetSettings::monitor).
class HeadsetSpectator
{
  public:
    struct Room
    {
        const headset::HeadsetFrame& frame;       // where the person is
        const headset::Placement& place;          // where the scene is
        std::pair<Eigen::Vector3f, float> bounds; // of the scene
    };
    // Once per frame of the window. `main` is the view the headset shows, the first in `views`: its camera shows
    // what the settings say; in the others, one sees the person in the scene. `room`: none while nobody wears the
    // headset; the cameras are the user's again then.
    void update(float dt, const headset::HeadsetSettings& settings, const std::optional<Room>& room,
                const std::vector<View*>& views);

    // The main view's camera stands beside the person: it says nothing about how the user looks at the scene.
    bool beside_person() const
    {
        return m_beside.has_value();
    }

  private:
    void stand_beside(const Room& room, View& view);

    std::optional<Eigen::Isometry3d> m_steady_eye; // room; smoothed (HeadsetSettings::steady)
    // The camera beside the person stands in the room: where the scene was when it was last updated, and where
    // the camera was before.
    std::optional<headset::Placement> m_beside;
    std::optional<Camera> m_camera_before;
    const View* m_view = nullptr; // (only compared)
};

} // namespace mesh_tools::viewer

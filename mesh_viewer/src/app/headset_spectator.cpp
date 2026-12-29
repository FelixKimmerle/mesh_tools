#include "headset_spectator.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace mesh_tools::viewer
{

using Eigen::Isometry3d;
using Eigen::Quaterniond;
using Eigen::Vector3d;
using headset::MonitorView;
using headset::Placement;

namespace
{

Isometry3d mix(const Isometry3d& a, const Isometry3d& b, double t)
{
    Isometry3d out = Isometry3d::Identity();
    out.linear() = Quaterniond(a.linear()).slerp(t, Quaterniond(b.linear())).toRotationMatrix();
    out.translation() = a.translation() + t * (b.translation() - a.translation());
    return out;
}

bool same(const Placement& a, const Placement& b)
{
    return a.scale == b.scale && a.position == b.position && a.rotation.coeffs() == b.rotation.coeffs();
}

// Where somebody beside the person sees them and the scene.
void frame_person(const HeadsetSpectator::Room& room, Camera& camera)
{
    const Placement& place = room.place;
    const Vector3d person = room.frame.head.translation() - Vector3d(0.0, 0.35, 0.0);
    const Vector3d scene = place.to_room(room.bounds.first.cast<double>());
    const double person_radius = 0.75, scene_radius = room.bounds.second * place.scale;
    Vector3d center = person;
    double radius = 1.6;
    if (scene_radius < 1.5) // both; larger, it is all around them
    {
        const Vector3d to_scene = scene - person;
        const double apart = to_scene.norm();
        radius = std::clamp(0.5 * (apart + person_radius + scene_radius), person_radius, 4.0);
        center += to_scene * std::clamp((radius - person_radius) / std::max(apart, 1e-6), 0.0, 1.0);
    }
    const Vector3d direction = headset::heading(room.frame.head) * Vector3d(-0.85, -0.3, -0.4);
    const Quaterniond to_scene = place.rotation.conjugate();
    camera.look_along((to_scene * direction).cast<float>(), (to_scene * Vector3d::UnitY()).cast<float>(),
                      /*animate=*/false);
    camera.frame(place.to_scene(center).cast<float>(), static_cast<float>(radius / place.scale), /*animate=*/false);
}

} // namespace

void HeadsetSpectator::stand_beside(const Room& room, View& view)
{
    Camera& camera = view.camera;
    const Placement& place = room.place;
    if (!m_beside)
    {
        m_camera_before = camera;
        m_view = &view;
        frame_person(room, camera);
    }
    else if (!same(*m_beside, place)) // it stays where it is in the room
    {
        const Placement& was = *m_beside;
        camera.target = place.to_scene(was.to_room(camera.target.cast<double>())).cast<float>();
        camera.distance = static_cast<float>(double(camera.distance) * was.scale / place.scale);
        camera.orientation =
            (place.rotation.conjugate() * was.rotation * camera.orientation.cast<double>()).normalized().cast<float>();
    }
    m_beside = place;
}

void HeadsetSpectator::update(float dt, const headset::HeadsetSettings& settings, const std::optional<Room>& room,
                              const std::vector<View*>& views)
{
    for (View* view : views)
    {
        view->camera.head.reset();
        view->camera.also_visible.reset();
        if (room)
        {
            const Vector3d person = room->frame.head.translation() - Vector3d(0.0, 0.6, 0.0);
            view->camera.also_visible = {room->place.to_scene(person).cast<float>(),
                                         static_cast<float>(1.5 / room->place.scale)};
        }
    }
    if (views.empty())
    {
        return;
    }
    const bool beside = room && settings.monitor == MonitorView::Scene;
    if (m_beside && (!beside || m_view != views.front()))
    {
        // back to where the camera was
        const auto it = std::find(views.begin(), views.end(), m_view);
        if (it != views.end() && m_camera_before)
        {
            (*it)->camera.target = m_camera_before->target;
            (*it)->camera.distance = m_camera_before->distance;
            (*it)->camera.orientation = m_camera_before->orientation;
        }
        m_beside.reset();
    }
    if (beside)
    {
        stand_beside(*room, *views.front());
    }
    if (room && (settings.monitor == MonitorView::RightEye || settings.monitor == MonitorView::LeftEye))
    {
        const Isometry3d& eye = room->frame.eyes[settings.monitor == MonitorView::LeftEye ? 0 : 1].pose;
        const bool jump = !m_steady_eye || (m_steady_eye->translation() - eye.translation()).norm() > 0.5;
        m_steady_eye = jump || !settings.steady ? eye : mix(*m_steady_eye, eye, 1.0 - std::exp(-double(dt) / 0.12));
        const headset::ClipRange clip = headset::clip_range(room->place, m_steady_eye->translation(),
                                                            room->bounds.first.cast<double>(), room->bounds.second);
        HeadView head = headset::head_view(*m_steady_eye, room->place, clip);
        head.fov_y = settings.field_of_view * std::numbers::pi_v<float> / 180.0f;
        views.front()->camera.head = head;
    }
    else
    {
        m_steady_eye.reset();
    }
}

} // namespace mesh_tools::viewer

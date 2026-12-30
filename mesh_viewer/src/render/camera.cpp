#include "camera.hpp"

#include <algorithm>
#include <cmath>
#include <tuple>

namespace mesh_tools::viewer
{

namespace
{
constexpr float orbit_sensitivity = 0.005f; // rad per pixel
constexpr float zoom_step = 0.9f;           // distance factor per wheel step

Eigen::Quaternionf frame_looking_along(const Eigen::Vector3f& direction, const Eigen::Vector3f& up_hint)
{
    const Eigen::Vector3f f = direction.normalized();
    Eigen::Vector3f r = f.cross(up_hint);
    if (r.squaredNorm() < 1e-12f) // up parallel to direction: pick any perpendicular
    {
        r = f.cross(std::abs(f.z()) < 0.9f ? Eigen::Vector3f::UnitZ() : Eigen::Vector3f::UnitX());
    }
    r.normalize();
    const Eigen::Vector3f u = r.cross(f);

    Eigen::Matrix3f m;
    m.col(0) = r;  // camera +X = screen right
    m.col(1) = u;  // camera +Y = screen up
    m.col(2) = -f; // camera looks down -Z
    return Eigen::Quaternionf(m).normalized();
}
} // namespace

Eigen::Matrix4f Frustum::view_matrix() const
{
    const Eigen::Matrix3d rot_t = orientation.cast<double>().toRotationMatrix().transpose(); // world -> view
    Eigen::Matrix4f view = Eigen::Matrix4f::Identity();
    view.topLeftCorner<3, 3>() = rot_t.cast<float>();
    view.topRightCorner<3, 1>() = (-rot_t * eye).cast<float>();
    return view;
}

Eigen::Matrix4f Frustum::projection_matrix() const
{
    Eigen::Matrix4f proj = Eigen::Matrix4f::Zero();
    proj(0, 0) = 1.0f / half.x();
    proj(0, 2) = center.x() / half.x();
    proj(1, 1) = -1.0f / half.y(); // Vulkan Y-flip
    proj(1, 2) = -center.y() / half.y();
    proj(2, 2) = z_far / (z_near - z_far);
    proj(2, 3) = -(z_far * z_near) / (z_far - z_near);
    proj(3, 2) = -1.0f;
    return proj;
}

ToPicture Frustum::to_picture(const Eigen::Matrix4d& model) const
{
    const Eigen::Matrix4d projection = projection_matrix().cast<double>();
    const Eigen::Matrix3d linear = model.topLeftCorner<3, 3>();
    const Eigen::Matrix3d to_view = orientation.cast<double>().toRotationMatrix().transpose() * linear;
    const Eigen::Vector3d at = linear.inverse() * (eye - model.topRightCorner<3, 1>()); // the eye, in the model
    // The shader gets it rounded. The rest is a tiny shift of the picture, exact enough as it is.
    const Eigen::Vector3d near = at.allFinite() ? Eigen::Vector3d(at.cast<float>().cast<double>()) // (a flat model)
                                                : Eigen::Vector3d(Eigen::Vector3d::Zero());
    const Eigen::Vector3d rest =
        to_view * near + orientation.cast<double>().conjugate() * (model.topRightCorner<3, 1>() - eye);
    ToPicture out;
    for (int i = 0; i < 3; ++i)
    {
        const Eigen::RowVector3d row = projection.row(i < 2 ? i : 3).head<3>();
        const Eigen::RowVector3d per_position = row * to_view;
        std::copy_n(Eigen::RowVector3f(per_position.cast<float>()).data(), 3, out.rows.begin() + 4 * i);
        out.rows[size_t(4 * i + 3)] = static_cast<float>(row.dot(rest));
    }
    std::copy_n(Eigen::Vector3f(near.cast<float>()).data(), 3, out.rows.begin() + 12);
    out.rows[15] = static_cast<float>(-projection(2, 2));
    out.depth_offset = static_cast<float>(projection(2, 3));
    return out;
}

Eigen::Vector3f Frustum::ray_direction(const Eigen::Vector2f& ndc) const
{
    return orientation * Eigen::Vector3f(center.x() + ndc.x() * half.x(), center.y() - ndc.y() * half.y(), -1.0f);
}

Camera::Camera()
{
    set_view(ViewPreset::Isometric, false);
}

Eigen::Vector3f Camera::position() const
{
    return target + orientation * Eigen::Vector3f(0.0f, 0.0f, distance);
}

Eigen::Vector3f Camera::forward() const
{
    return shown_orientation() * Eigen::Vector3f(0.0f, 0.0f, -1.0f);
}

Eigen::Vector3f Camera::up() const
{
    return shown_orientation() * Eigen::Vector3f::UnitY();
}

Eigen::Vector3f Camera::right() const
{
    return shown_orientation() * Eigen::Vector3f::UnitX();
}

float Camera::view_height() const
{
    return 2.0f * distance * std::tan(fov_y / 2.0f);
}

Eigen::Vector3f Camera::window_center() const
{
    if (!window)
    {
        return target;
    }
    return target - forward() * (window->depth * window->scale * view_height());
}

Eigen::Vector3f Camera::eye() const
{
    if (head)
    {
        return head->eye.cast<float>();
    }
    if (!window)
    {
        return position();
    }
    return window_center() + orientation * window->eye * (window->scale * view_height());
}

std::pair<float, float> Camera::clip_planes() const
{
    if (head)
    {
        return {head->z_near, head->z_far};
    }
    // Tight near / far planes around the scene's bounding sphere keep depth precision. The planes are
    // perpendicular to the view axis, so what counts is the sphere's depth, not its distance (with
    // the distance, the near plane cut into scenes far from the middle of the view).
    const float depth = (scene_center - eye()).dot(forward());
    const float r = 1.5f * scene_radius;
    float z_far = depth + r, z_near = depth - r;
    if (also_visible)
    {
        const float other = (also_visible->first - eye()).dot(forward());
        z_far = std::max(z_far, other + also_visible->second);
        z_near = std::min(z_near, other - also_visible->second);
    }
    z_far = std::max(z_far, r * 1e-3f);
    z_near = std::max(z_near, z_far * 1e-3f);
    if (window) // things at the window itself (a frame, a box behind it) stay visible
    {
        z_near = std::clamp(0.98f * window->eye.z() * window->scale * view_height(), z_far * 1e-3f, z_near);
    }
    return {z_near, z_far};
}

Frustum Camera::frustum(float view_aspect) const
{
    Frustum f;
    f.eye = head ? head->eye : Eigen::Vector3d(eye().cast<double>());
    f.orientation = shown_orientation();
    if (head)
    {
        const float tan_half = std::tan(head->fov_y / 2.0f);
        f.half = {view_aspect * tan_half, tan_half};
    }
    else if (window)
    {
        const float depth = std::max(window->eye.z(), 1e-3f);
        f.half = Eigen::Vector2f(view_aspect, 1.0f) * (0.5f / depth);
        f.center = -window->eye.head<2>() / depth;
    }
    else
    {
        const float tan_half = std::tan(fov_y / 2.0f);
        f.half = {view_aspect * tan_half, tan_half};
    }
    std::tie(f.z_near, f.z_far) = clip_planes();
    return f;
}

void Camera::orbit(float dx, float dy)
{
    m_anim_active = false;
    const Eigen::AngleAxisf yaw(-dx * orbit_sensitivity, orientation * Eigen::Vector3f::UnitY());
    const Eigen::AngleAxisf pitch(-dy * orbit_sensitivity, orientation * Eigen::Vector3f::UnitX());
    orientation = (yaw * pitch * orientation).normalized();
}

void Camera::pan(float dx, float dy, float viewport_height)
{
    m_anim_active = false;
    m_framed = false;
    // Move the target in the view plane so the point under the cursor follows it.
    const float world_per_pixel = view_height() / std::max(viewport_height, 1.0f);
    target += orientation * Eigen::Vector3f(-dx, dy, 0.0f) * world_per_pixel;
}

void Camera::zoom(float wheel_steps)
{
    m_anim_active = false;
    m_framed = false;
    distance *= std::pow(zoom_step, wheel_steps);
    distance = std::clamp(distance, scene_radius * 1e-3f, scene_radius * 100.0f);
}

void Camera::set_scene_bounds(const Eigen::Vector3f& center, float radius)
{
    scene_center = center;
    scene_radius = std::max(radius, 1e-6f);
}

float Camera::fit_factor() const
{
    const float half_y = fov_y / 2.0f;
    const float half_x = std::atan(std::tan(half_y) * std::max(aspect, 1e-3f));
    return 1.1f / std::sin(std::min(half_y, half_x));
}

void Camera::set_aspect(float new_aspect)
{
    if (!(new_aspect > 0.0f) || new_aspect == aspect)
    {
        return;
    }
    const float before = fit_factor();
    aspect = new_aspect;
    if (m_framed)
    {
        scale_distance(fit_factor() / before);
    }
}

void Camera::set_field_of_view(float new_fov_y)
{
    if (!(new_fov_y > 0.0f) || new_fov_y == fov_y)
    {
        return;
    }
    const float fit_before = fit_factor(), height_before = std::tan(fov_y / 2.0f);
    fov_y = new_fov_y;
    scale_distance(m_framed ? fit_factor() / fit_before : height_before / std::tan(fov_y / 2.0f));
}

void Camera::scale_distance(float factor)
{
    distance *= factor;
    m_framed_distance *= factor;
    m_to_distance *= factor;
    m_from_distance *= factor;
}

void Camera::go_to(Camera other)
{
    other.set_field_of_view(fov_y);
    target = other.target;
    distance = other.distance;
    orientation = other.orientation;
    m_framed_distance = other.m_framed_distance;
}

void Camera::fit(bool animate)
{
    frame(scene_center, scene_radius, animate);
}

void Camera::frame(const Eigen::Vector3f& center, float radius, bool animate)
{
    m_framed_distance = std::max(radius, 1e-6f) * fit_factor();
    animate_to(center, m_framed_distance, orientation, animate);
    m_framed = true;
}

Camera::FrustumFitter Camera::make_frustum_fitter(const Eigen::Vector3f& center, float margin) const
{
    const float tan_y = std::tan(fov_y * 0.5f);
    const float tan_x = tan_y * std::max(aspect, 1e-3f);
    return FrustumFitter{
        .center = center,
        .r = orientation * Eigen::Vector3f::UnitX(),
        .u = orientation * Eigen::Vector3f::UnitY(),
        .back = orientation * Eigen::Vector3f::UnitZ(),
        .scale_x = margin / tan_x,
        .scale_y = margin / tan_y,
        .max_dist = 0.0f,
    };
}

void Camera::frame_distance(const Eigen::Vector3f& center, float dist, bool animate)
{
    m_framed_distance = std::max(dist, 1e-6f);
    animate_to(center, m_framed_distance, orientation, animate);
    m_framed = true;
}

void Camera::center_on(const Eigen::Vector3f& center, bool animate)
{
    animate_to(center, distance, orientation, animate);
}

void Camera::look_along(const Eigen::Vector3f& direction, const Eigen::Vector3f& up_hint, bool animate)
{
    animate_to(target, distance, frame_looking_along(direction, up_hint), animate);
}

std::optional<ViewPreset> parse_view_preset(std::string_view name)
{
    static constexpr std::pair<std::string_view, ViewPreset> presets[] = {
        {"iso", ViewPreset::Isometric}, {"isometric", ViewPreset::Isometric},
        {"+x", ViewPreset::PosX},       {"x", ViewPreset::PosX},
        {"-x", ViewPreset::NegX},       {"+y", ViewPreset::PosY},
        {"y", ViewPreset::PosY},        {"-y", ViewPreset::NegY},
        {"+z", ViewPreset::PosZ},       {"z", ViewPreset::PosZ},
        {"-z", ViewPreset::NegZ}};
    for (const auto& [text, preset] : presets)
    {
        if (name == text)
        {
            return preset;
        }
    }
    return std::nullopt;
}

void Camera::set_view(ViewPreset preset, bool animate)
{
    // ParaView conventions: X / Y views have +Z up, Z views have +Y up.
    const Eigen::Vector3f z_up = Eigen::Vector3f::UnitZ();
    const Eigen::Vector3f y_up = Eigen::Vector3f::UnitY();
    Eigen::Quaternionf q;
    switch (preset)
    {
    case ViewPreset::PosX:
        q = frame_looking_along({1, 0, 0}, z_up);
        break;
    case ViewPreset::NegX:
        q = frame_looking_along({-1, 0, 0}, z_up);
        break;
    case ViewPreset::PosY:
        q = frame_looking_along({0, 1, 0}, z_up);
        break;
    case ViewPreset::NegY:
        q = frame_looking_along({0, -1, 0}, z_up);
        break;
    case ViewPreset::PosZ:
        q = frame_looking_along({0, 0, 1}, y_up);
        break;
    case ViewPreset::NegZ:
        q = frame_looking_along({0, 0, -1}, y_up);
        break;
    case ViewPreset::Isometric:
        q = frame_looking_along({-1, -1, -1}, z_up); // camera in the (+,+,+) octant
        break;
    }
    // Presets also re-center on the scene, like ParaView.
    m_framed_distance = scene_radius * fit_factor();
    animate_to(scene_center, m_framed_distance, q, animate);
    m_framed = true;
}

void Camera::animate_to(const Eigen::Vector3f& new_target, float new_distance,
                        const Eigen::Quaternionf& new_orientation, bool animate)
{
    if (!animate)
    {
        target = new_target;
        distance = new_distance;
        orientation = new_orientation;
        m_anim_active = false;
        return;
    }
    m_from_target = target;
    m_from_distance = distance;
    m_from_orientation = orientation;
    m_to_target = new_target;
    m_to_distance = new_distance;
    m_to_orientation = new_orientation;
    m_anim_time = 0.0f;
    m_anim_active = true;
    // Same view direction (focus / center): the pivot may still be an old focus point far behind
    // the new target (orbiting and zooming keep it). Lerping that pivot while the distance shrinks
    // dives towards the old point first and then backs out. Move the pivot along the view ray to
    // the new target's depth instead (the same camera, nothing jumps): then the target only moves
    // sideways and the camera travels monotonically.
    m_keep_direction = orientation.angularDistance(new_orientation) < 1e-4f;
    if (m_keep_direction)
    {
        const Eigen::Vector3f eye = position();
        const Eigen::Vector3f ahead = orientation * -Eigen::Vector3f::UnitZ();
        const float depth = (new_target - eye).dot(ahead);
        if (depth > 1e-6f)
        {
            m_from_target = eye + ahead * depth;
            m_from_distance = depth;
        }
    }
}

bool Camera::update(float dt)
{
    if (!m_anim_active)
    {
        return false;
    }
    m_anim_time += dt;
    const float t = smoothstep01(m_anim_time / m_anim_duration);
    // Interpolate distance logarithmically so zooming feels uniform.
    distance = m_from_distance * std::pow(m_to_distance / m_from_distance, t);
    // Remaining sideways offset of the target. Zooming in: shrinks with the distance as well, so
    // the new target moves steadily towards the screen center instead of first drifting outwards
    // (a fixed world step looks ever larger the closer the camera gets). Zooming out / panning:
    // linear in world space.
    float remaining = 1.0f - t;
    if (m_keep_direction)
    {
        remaining *= std::min(1.0f, distance / m_from_distance);
    }
    target = m_to_target + (m_from_target - m_to_target) * remaining;
    orientation = m_from_orientation.slerp(t, m_to_orientation).normalized();
    if (m_anim_time >= m_anim_duration)
    {
        m_anim_active = false;
    }
    return true;
}

} // namespace mesh_tools::viewer

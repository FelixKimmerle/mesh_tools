#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <array>
#include <numbers>
#include <optional>
#include <string_view>
#include <utility>

namespace mesh_tools::viewer
{

// Standard view directions (as in ParaView's camera toolbar).
enum class ViewPreset
{
    PosX, // looking along +X (from the -X side)
    NegX,
    PosY,
    NegY,
    PosZ,
    NegZ,
    Isometric,
};

// "iso", "+x", "x", "-x", ... "-z" (looking along that axis).
std::optional<ViewPreset> parse_view_preset(std::string_view name);

// How a vertex shader brings the positions of a model into the picture (shaders/to_picture.glsl). As exact as the
// positions are, also for a small thing beside a viewer who stands in a huge scene.
struct ToPicture
{
    // Of `near`-relative positions: the rows for x, y and w in clip space. Then `near` itself, a place at the eye, and
    // the depth per w.
    std::array<float, 16> rows{};
    float depth_offset = 0.0f; // the depth at w = 0
};

// The pyramid a view shows, in the form everything that projects or casts rays needs it (renderer,
// picking, labels): the eye, the view axes and the extent of the image at depth 1 in front of the
// eye. `center` is not zero when the eye does not sit in front of the middle of the image.
struct Frustum
{
    Eigen::Vector3d eye = Eigen::Vector3d::Zero();                   // (double: see to_picture())
    Eigen::Quaternionf orientation = Eigen::Quaternionf::Identity(); // view -> world (x right, y up, z back)
    Eigen::Vector2f center = Eigen::Vector2f::Zero();                // middle of the image at depth 1 (x right, y up)
    Eigen::Vector2f half = Eigen::Vector2f::Ones();                  // half width / height of the image at depth 1
    float z_near = 0.1f;
    float z_far = 1.0f;

    Eigen::Vector3f forward() const // unit vector
    {
        return orientation * -Eigen::Vector3f::UnitZ();
    }
    Eigen::Matrix4f view_matrix() const;
    // Vulkan conventions: depth 0..1, y down in clip space.
    Eigen::Matrix4f projection_matrix() const;
    // For things with this model matrix: what their vertex shader needs (shaders/to_picture.glsl).
    ToPicture to_picture(const Eigen::Matrix4d& model) const;
    // World direction through a point of the image (-1..1, y down as in clip space), scaled so that
    // the ray parameter is the view depth.
    Eigen::Vector3f ray_direction(const Eigen::Vector2f& ndc) const;
};

// The view as a window in space that a viewer looks through (parallax view): the image is a flat
// rectangle facing the camera's axes, and the eye may be anywhere in front of it. All lengths are in
// heights of the window.
struct WindowView
{
    Eigen::Vector3f eye = {0.0f, 0.0f, 1.0f}; // relative to the middle of the window: x right, y up, z to the viewer
    float depth = 0.0f;                       // how far the camera's target lies behind the window
    float scale = 1.0f;                       // height of the window / Camera::view_height()

    bool operator==(const WindowView&) const = default;
};

// Where somebody in the scene looks (a headset): the view shows what they see instead of the orbit
// camera's picture.
struct HeadView
{
    Eigen::Vector3d eye = Eigen::Vector3d::Zero();
    Eigen::Quaternionf orientation = Eigen::Quaternionf::Identity(); // view -> world (x right, y up, z back)
    float fov_y = 70.0f * std::numbers::pi_v<float> / 180.0f;
    float z_near = 0.1f;
    float z_far = 1.0f;
};

// Orbit camera around `target` with free rotation (no pitch limit).
//
// The camera frame is stored as a quaternion (camera -> world); the camera sits
// at `distance` along its local +Z axis and looks down its local -Z axis.
// Projection follows Vulkan conventions (depth 0..1, Y down in clip space).
//
// With `window` set, target / orientation / distance place a window in the scene (zoom is the scale
// of the scene behind it), and the eye is the viewer's instead of the orbit position.
//
// With `head` set, that is what is shown; the orbit camera keeps its place for when it is gone.
class Camera
{
  public:
    Camera();

    Eigen::Vector3f target = {0.0f, 0.0f, 0.0f};
    float distance = 4.0f;
    Eigen::Quaternionf orientation = Eigen::Quaternionf::Identity();
    static constexpr float usual_fov_y = 45.0f * std::numbers::pi_v<float> / 180.0f;
    float fov_y = usual_fov_y; // (set_field_of_view() keeps the size of things)
    // Width / height of the view. Framing fits the narrower direction (a tall view: the width).
    float aspect = 1.0f;

    // Bounding sphere of the scene, used for near / far planes, zoom limits and fitting.
    Eigen::Vector3f scene_center = {0.0f, 0.0f, 0.0f};
    float scene_radius = 1.0f;

    std::optional<WindowView> window;
    std::optional<HeadView> head; // goes before `window`
    // Something beside the scene that the near and far planes must not cut off (center, radius).
    std::optional<std::pair<Eigen::Vector3f, float>> also_visible;

    Eigen::Vector3f position() const; // of the orbit camera (see eye())
    Eigen::Vector3f eye() const;      // where the scene is seen from: position(), or the viewer's eye
    Eigen::Vector3f forward() const;  // unit vector into the screen (without `head`: towards the target)
    Eigen::Vector3f up() const;      // screen up in world space
    Eigen::Vector3f right() const;   // screen right in world space

    // Height of the scene the view shows at the target's depth (world units).
    float view_height() const;
    Eigen::Vector3f window_center() const; // middle of the window in the scene (the target without `window`)

    Frustum frustum(float view_aspect) const;
    Eigen::Matrix4f view_matrix() const
    {
        return frustum(aspect).view_matrix();
    }
    // View space depths of the near / far clip planes (used by frustum()).
    std::pair<float, float> clip_planes() const;
    Eigen::Matrix4f projection_matrix(float view_aspect) const
    {
        return frustum(view_aspect).projection_matrix();
    }
    Eigen::Matrix4f view_projection(float view_aspect) const
    {
        const Frustum f = frustum(view_aspect);
        return f.projection_matrix() * f.view_matrix();
    }

    // --- Interaction (deltas in pixels / wheel steps); cancel running animations ---
    // Trackball-style: horizontal drag turns around the screen up axis, vertical
    // drag around the screen right axis. Works in any orientation.
    void orbit(float dx, float dy);
    void pan(float dx, float dy, float viewport_height);
    void zoom(float wheel_steps);

    // --- Presets (animated) ---
    void set_scene_bounds(const Eigen::Vector3f& center, float radius);
    void fit(bool animate = true);
    // Frames an arbitrary bounding sphere (e.g. one object), keeping the view direction.
    void frame(const Eigen::Vector3f& center, float radius, bool animate = true);
    // Tight perspective fit along the current view direction for a cloud of world points.
    struct FrustumFitter
    {
        Eigen::Vector3f center;
        Eigen::Vector3f r;
        Eigen::Vector3f u;
        Eigen::Vector3f back;
        float scale_x = 1.0f;
        float scale_y = 1.0f;
        float max_dist = 0.0f;

        void include(const Eigen::Vector3f& p)
        {
            const Eigen::Vector3f d = p - center;
            const float req = d.dot(back) + std::max(std::abs(d.dot(r)) * scale_x, std::abs(d.dot(u)) * scale_y);
            max_dist = std::max(max_dist, req);
        }
    };
    FrustumFitter make_frustum_fitter(const Eigen::Vector3f& center, float margin = 1.08f) const;
    void frame_distance(const Eigen::Vector3f& center, float dist, bool animate = false);
    // Orbits around `center` from the current distance and direction (only the target moves).
    void center_on(const Eigen::Vector3f& center, bool animate = true);
    void set_view(ViewPreset preset, bool animate = true);
    // Looks along `direction` with `up` as screen up, keeping the current target / distance.
    void look_along(const Eigen::Vector3f& direction, const Eigen::Vector3f& up, bool animate = true);

    // The view's width / height changed (a resized panel, an image tile): a camera framed by
    // fit() / frame() / a preset moves so the framed sphere fits again; after panning or zooming
    // by hand it stays.
    void set_aspect(float aspect);

    // Another perspective: the camera moves, so that what is in the middle stays as large as it was. A framed scene
    // stays framed.
    void set_field_of_view(float fov_y);
    // The scene got larger or smaller around the camera (not a zoom).
    void scale_distance(float factor);
    // How far the camera has come closer since the scene (or a part of it) was framed. < 0: further away.
    float closer() const
    {
        return m_framed_distance - distance;
    }
    // Goes where another one is, which may have another field of view.
    void go_to(Camera other);

    // Advances a running animation. Returns true while animating.
    bool update(float dt);
    bool animating() const
    {
        return m_anim_active;
    }

  private:
    const Eigen::Quaternionf& shown_orientation() const
    {
        return head ? head->orientation : orientation;
    }
    // Distance per radius that fits a sphere into the view in both directions (with a margin).
    float fit_factor() const;
    void animate_to(const Eigen::Vector3f& target, float distance, const Eigen::Quaternionf& orientation, bool animate);

    bool m_anim_active = false;
    bool m_framed = false; // the distance is a fit (frame / fit / preset), not the user's
    float m_framed_distance = 4.0f; // at the last fit
    bool m_keep_direction = false; // the running animation keeps the orientation (focus / center)
    float m_anim_time = 0.0f;
    float m_anim_duration = 0.35f;
    Eigen::Vector3f m_from_target, m_to_target;
    float m_from_distance = 1.0f, m_to_distance = 1.0f;
    Eigen::Quaternionf m_from_orientation, m_to_orientation;
};

// Smooth ease-in-out on [0, 1].
inline float smoothstep01(float t)
{
    t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
    return t * t * (3.0f - 2.0f * t);
}

} // namespace mesh_tools::viewer

#include "ray_picker.hpp"

#include "render/camera.hpp"

#include <chrono>
#include <cmath>

namespace mesh_tools::viewer
{

proc::spatial::Ray RayPicker::pixel_ray(const Camera& camera, const Eigen::Vector2f& pixel,
                                        const Eigen::Vector2f& viewport)
{
    // Pixel center -> NDC (Vulkan: y down).
    const float x = 2.0f * (pixel.x() + 0.5f) / viewport.x() - 1.0f;
    const float y = 2.0f * (pixel.y() + 0.5f) / viewport.y() - 1.0f;

    // Built straight from the camera frame instead of unprojecting with the inverse
    // view-projection: that inverse is badly conditioned in float (scene far from the
    // origin, near plane clamped to far * 1e-4 when zoomed in) and was off by many pixels.
    const float tan_half = std::tan(camera.fov_y / 2.0f);
    const float aspect = viewport.x() / viewport.y();
    const Eigen::Vector3f dir_view(x * aspect * tan_half, -y * tan_half, -1.0f); // view depth 1 per unit t
    const auto [z_near, z_far] = camera.clip_planes();

    proc::spatial::Ray ray;
    ray.origin = camera.position();
    ray.direction = camera.orientation * dir_view;
    ray.t_min = z_near; // t = view depth: clip exactly like the rasterizer
    ray.t_max = z_far;
    return ray;
}

PickResult RayPicker::pick(const PickRequest& req)
{
    const auto start = std::chrono::steady_clock::now();
    PickResult result;

    const proc::spatial::Ray world_ray = pixel_ray(*req.camera, req.pixel, req.viewport);
    float best_t = world_ray.t_max;

    for (const DrawItem& item : req.items)
    {
        if (!item.faces)
        {
            continue;
        }
        // Model space ray; t stays comparable between items (affine transform).
        proc::spatial::Ray ray = world_ray.transformed(item.model.inverse());
        ray.t_max = best_t;
        if (const auto hit = item.faces->closest_hit(ray, req.shrink, item.visible_blocks))
        {
            best_t = hit->t;
            const proc::CellRef cell = item.faces->face_cell(hit->face);
            result.hit = PickHit{item.object, cell.block, cell.cell};
            result.distance = (world_ray.direction * hit->t).norm();
        }
    }

    result.milliseconds = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    return result;
}

} // namespace mesh_tools::viewer

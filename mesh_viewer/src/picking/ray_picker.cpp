#include "ray_picker.hpp"

#include "render/camera.hpp"

#include <chrono>
#include <cmath>

namespace mesh_tools::viewer
{

namespace
{
Eigen::Vector3f to_vec(const std::array<float, 3>& a)
{
    return {a[0], a[1], a[2]};
}
} // namespace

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

const proc::SurfaceBvh& RayPicker::bvh_for(const std::shared_ptr<const MeshGeometry>& geometry)
{
    // Drop entries whose geometry is gone (address could be reused).
    std::erase_if(m_cache, [](const auto& entry) { return entry.second.geometry.expired(); });

    if (geometry->bvh)
        return *geometry->bvh; // prebuilt in the background with the geometry
    Cached& entry = m_cache[geometry.get()];
    if (!entry.bvh)
    {
        entry.geometry = geometry;
        entry.bvh = proc::build_surface_bvh(*geometry);
    }
    return *entry.bvh;
}

PickResult RayPicker::pick(const PickRequest& req)
{
    const auto start = std::chrono::steady_clock::now();
    PickResult result;

    const proc::spatial::Ray world_ray = pixel_ray(*req.camera, req.pixel, req.viewport);
    float best_t = world_ray.t_max;

    for (const DrawItem& item : req.items)
    {
        if (!item.geometry)
            continue;
        const MeshGeometry& g = *item.geometry;
        const proc::SurfaceBvh& bvh = bvh_for(item.geometry);

        // Model space ray; t stays comparable between items (affine transform).
        proc::spatial::Ray ray = world_ray.transformed(item.model.inverse());
        ray.t_max = best_t;

        auto test = [&](uint32_t triangle, const proc::spatial::Ray& r) -> std::optional<float> {
            const uint32_t i0 = g.surface_indices[3 * triangle];
            const uint32_t face = g.surface_vertex_face[i0];
            const uint32_t block = g.face_cells[face].block;
            if (block < item.visible_blocks.size() && !item.visible_blocks[block])
                return std::nullopt; // hidden block

            // Apply the exploded-view shrink exactly like the vertex shader.
            const Eigen::Vector3f c = to_vec(g.surface_vertices[i0].center);
            auto vertex = [&](int k) {
                const Eigen::Vector3f p = to_vec(g.surface_vertices[g.surface_indices[3 * triangle + k]].position);
                return Eigen::Vector3f(c + (p - c) * req.shrink);
            };
            const auto hit = proc::spatial::intersect_triangle(r, vertex(0), vertex(1), vertex(2));
            return hit ? std::optional<float>(hit->t) : std::nullopt;
        };

        if (const auto hit = bvh.closest_hit(ray, test))
        {
            best_t = hit->t;
            const uint32_t face = g.surface_vertex_face[g.surface_indices[3 * hit->triangle]];
            const proc::CellRef cell = g.face_cells[face];
            result.hit = PickHit{item.object, cell.block, cell.cell};
            result.distance = (world_ray.direction * hit->t).norm();
        }
    }

    result.milliseconds = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    return result;
}

} // namespace mesh_tools::viewer

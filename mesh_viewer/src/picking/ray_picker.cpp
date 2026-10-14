#include "ray_picker.hpp"

#include "render/camera.hpp"

#include <chrono>

namespace mesh_tools::viewer
{

namespace
{
Eigen::Vector3f to_vec(const std::array<float, 3>& a)
{
    return {a[0], a[1], a[2]};
}
} // namespace

std::vector<raytracing::Aabb> triangle_boxes(const MeshGeometry& g)
{
    const size_t triangles = g.surface_indices.size() / 3;
    std::vector<raytracing::Aabb> boxes(triangles);
    for (size_t t = 0; t < triangles; ++t)
    {
        for (int k = 0; k < 3; ++k)
            boxes[t].extend(to_vec(g.surface_vertices[g.surface_indices[3 * t + k]].position));
        boxes[t].extend(to_vec(g.surface_vertices[g.surface_indices[3 * t]].center)); // shrink target
    }
    return boxes;
}

raytracing::Ray RayPicker::pixel_ray(const Camera& camera, const Eigen::Vector2f& pixel,
                                     const Eigen::Vector2f& viewport)
{
    // Pixel center -> NDC (Vulkan: y down, depth 0..1).
    const float x = 2.0f * (pixel.x() + 0.5f) / viewport.x() - 1.0f;
    const float y = 2.0f * (pixel.y() + 0.5f) / viewport.y() - 1.0f;
    const Eigen::Matrix4f inv = camera.view_projection(viewport.x() / viewport.y()).inverse();
    const Eigen::Vector4f near_h = inv * Eigen::Vector4f(x, y, 0.0f, 1.0f);
    const Eigen::Vector4f far_h = inv * Eigen::Vector4f(x, y, 1.0f, 1.0f);
    const Eigen::Vector3f near_p = near_h.head<3>() / near_h.w();
    const Eigen::Vector3f far_p = far_h.head<3>() / far_h.w();

    raytracing::Ray ray;
    ray.origin = near_p;
    ray.direction = far_p - near_p; // t in [0, 1] spans near..far plane
    ray.t_min = 0.0f;
    ray.t_max = 1.0f;
    return ray;
}

const raytracing::Bvh& RayPicker::bvh_for(const std::shared_ptr<const MeshGeometry>& geometry)
{
    // Drop entries whose geometry is gone (address could be reused).
    std::erase_if(m_cache, [](const auto& entry) { return entry.second.geometry.expired(); });

    Cached& entry = m_cache[geometry.get()];
    if (!entry.bvh)
    {
        entry.geometry = geometry;
        entry.bvh = std::make_shared<raytracing::Bvh>(triangle_boxes(*geometry));
    }
    return *entry.bvh;
}

PickResult RayPicker::pick(const PickRequest& req)
{
    const auto start = std::chrono::steady_clock::now();
    PickResult result;

    const raytracing::Ray world_ray = pixel_ray(*req.camera, req.pixel, req.viewport);
    float best_t = world_ray.t_max;

    for (const DrawItem& item : req.items)
    {
        if (!item.geometry)
            continue;
        const MeshGeometry& g = *item.geometry;
        const raytracing::Bvh& bvh = bvh_for(item.geometry);

        // Model space ray; t stays comparable between items (affine transform).
        raytracing::Ray ray = world_ray.transformed(item.model.inverse());
        ray.t_max = best_t;

        auto test = [&](uint32_t triangle, const raytracing::Ray& r) -> std::optional<float> {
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
            const auto hit = raytracing::intersect_triangle(r, vertex(0), vertex(1), vertex(2));
            return hit ? std::optional<float>(hit->t) : std::nullopt;
        };

        if (const auto hit = bvh.closest_hit(ray, test))
        {
            best_t = hit->t;
            const uint32_t face = g.surface_vertex_face[g.surface_indices[3 * hit->primitive]];
            const proc::CellRef cell = g.face_cells[face];
            result.hit = PickHit{item.object, cell.block, cell.cell};
            result.distance = (world_ray.direction * hit->t).norm();
        }
    }

    result.milliseconds = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    return result;
}

} // namespace mesh_tools::viewer

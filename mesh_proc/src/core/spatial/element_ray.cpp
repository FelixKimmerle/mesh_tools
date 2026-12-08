#include "element_ray.hpp"

#include "core/triangulation.hpp"

#include <array>

namespace mesh_tools::proc::spatial
{

std::optional<ElementFaceHit> intersect_element_faces(const Ray& ray, std::span<const FaceLoop> faces,
                                                      std::span<const Eigen::Vector3f> nodes)
{
    std::optional<ElementFaceHit> best;
    Ray r = ray;
    std::array<Eigen::Vector3f, max_loop_nodes> loop;
    for (uint32_t f = 0; f < faces.size(); ++f)
    {
        const FaceLoop& face = faces[f];
        for (uint8_t k = 0; k < face.num_nodes; ++k)
        {
            loop[k] = nodes[face.nodes[k]];
        }
        const LocalTriangulation tris = triangulate_loop(std::span<const Eigen::Vector3f>(loop.data(), face.num_nodes));
        for (uint8_t t = 0; t < tris.count; ++t)
        {
            const auto& tri = tris.triangles[t];
            if (const auto hit = intersect_triangle(r, loop[tri[0]], loop[tri[1]], loop[tri[2]]))
            {
                best = ElementFaceHit{f, hit->t};
                r.t_max = hit->t; // only closer hits from now on
            }
        }
    }
    return best;
}

} // namespace mesh_tools::proc::spatial

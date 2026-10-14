#pragma once

#include "picker.hpp"
#include "raytracing/bvh.hpp"
#include "raytracing/ray.hpp"

#include <memory>
#include <unordered_map>

namespace mesh_tools::viewer
{

// Picking by CPU ray tracing.
//
//   1. The clicked pixel is unprojected into a world-space ray (inverse view-projection).
//   2. Per draw item the ray is transformed into model space (inverse model matrix).
//   3. A BVH over the item's triangles (built on first use, cached per geometry)
//      finds the closest triangle; the exploded-view shrink is applied exactly.
//   4. The closest hit over all items wins; its triangle maps to face -> cell.
class RayPicker : public Picker
{
  public:
    const char* name() const override
    {
        return "ray tracing (CPU)";
    }
    PickResult pick(const PickRequest& request) override;

    // World-space ray through a pixel (also useful for other tools, e.g. measuring).
    static raytracing::Ray pixel_ray(const Camera& camera, const Eigen::Vector2f& pixel,
                                     const Eigen::Vector2f& viewport);

  private:
    struct Cached
    {
        std::weak_ptr<const MeshGeometry> geometry; // detects geometry that was freed / replaced
        std::shared_ptr<raytracing::Bvh> bvh;
    };
    const raytracing::Bvh& bvh_for(const std::shared_ptr<const MeshGeometry>& geometry);

    std::unordered_map<const MeshGeometry*, Cached> m_cache;
};

// Boxes of all surface triangles of a geometry, conservative for any shrink
// factor in [0, 1] (each box also contains the owning cell center).
std::vector<raytracing::Aabb> triangle_boxes(const MeshGeometry& geometry);

} // namespace mesh_tools::viewer

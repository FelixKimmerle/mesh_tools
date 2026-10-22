#pragma once

#include "core/spatial/bvh.hpp"
#include "core/spatial/ray.hpp"
#include "picker.hpp"

#include <memory>
#include <unordered_map>

namespace mesh_tools::viewer
{

// Picking by CPU ray tracing.
//
//   1. The clicked pixel becomes a world-space ray from the camera frame (no matrix inverse).
//   2. Per draw item the ray is transformed into model space (inverse model matrix).
//   3. A BVH over the item's triangles (usually prebuilt with the geometry by
//      proc::build_surface_bvh(), else built on first use and cached)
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
    static proc::spatial::Ray pixel_ray(const Camera& camera, const Eigen::Vector2f& pixel,
                                        const Eigen::Vector2f& viewport);

  private:
    struct Cached
    {
        std::weak_ptr<const MeshGeometry> geometry; // detects geometry that was freed / replaced
        std::shared_ptr<const proc::SurfaceBvh> bvh;
    };
    const proc::SurfaceBvh& bvh_for(const std::shared_ptr<const MeshGeometry>& geometry);

    std::unordered_map<const MeshGeometry*, Cached> m_cache;
};

} // namespace mesh_tools::viewer

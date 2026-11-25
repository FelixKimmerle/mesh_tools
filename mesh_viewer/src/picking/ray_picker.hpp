#pragma once

#include "core/spatial/bvh.hpp"
#include "core/spatial/ray.hpp"
#include "picker.hpp"


namespace mesh_tools::viewer
{

// Picking by CPU ray tracing.
//
//   1. The clicked pixel becomes a world-space ray from the camera frame (no matrix inverse).
//   2. Per draw item the ray is transformed into model space (inverse model matrix).
//   3. The item's FaceGeometry finds the closest face (BVH over triangles or cells,
//      built with the geometry); the exploded-view shrink is applied exactly.
//   4. The closest hit over all items wins; its face maps to the cell.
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

};

} // namespace mesh_tools::viewer

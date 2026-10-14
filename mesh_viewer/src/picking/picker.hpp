#pragma once

#include "render/viewport_renderer.hpp"
#include "scene/selection.hpp"

#include <Eigen/Dense>

#include <optional>
#include <span>

namespace mesh_tools::viewer
{

class Camera;

// One click to resolve.
struct PickRequest
{
    Eigen::Vector2f pixel;    // framebuffer pixel of the viewport target (origin top left)
    Eigen::Vector2f viewport; // viewport target size in pixels
    const Camera* camera = nullptr;
    std::span<const DrawItem> items; // what is currently drawn
    float shrink = 1.0f;             // exploded view shrink factor (1 = none)
};

struct PickResult
{
    std::optional<PickHit> hit;
    double milliseconds = 0.0;     // time spent picking (for comparing methods)
    std::optional<float> distance; // along the view ray, if the method knows it
};

// Finds what is under a pixel. Only surfaces (faces) are pickable for now.
//
// Two implementations for comparison:
//   RayPicker - CPU ray tracing against the displayed triangles (BVH accelerated)
//   GpuPicker - renders object / face ids into a 1x1 target and reads it back
class Picker
{
  public:
    virtual ~Picker() = default;
    virtual const char* name() const = 0;
    virtual PickResult pick(const PickRequest& request) = 0;
};

} // namespace mesh_tools::viewer

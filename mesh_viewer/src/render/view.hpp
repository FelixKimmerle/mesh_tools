#pragma once

#include "camera.hpp"
#include "render_settings.hpp"

namespace mesh_tools::viewer
{

// One look at a scene: the camera and the display settings (edges, explode, lighting, labels,
// legends...). The app has one; images, Python figures and (later) multiple viewports one each.
struct View
{
    Camera camera;
    RenderSettings settings;
};

} // namespace mesh_tools::viewer

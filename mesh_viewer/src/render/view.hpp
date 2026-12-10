#pragma once

#include "camera.hpp"
#include "render_settings.hpp"

#include <cstdint>
#include <unordered_set>

namespace mesh_tools::viewer
{

// One look at a scene: the camera and the display settings (edges, explode, lighting, labels,
// legends...). The app has one; images, Python figures and (later) multiple viewports one each.
struct View
{
    Camera camera;
    RenderSettings settings;
    // Scene items (meshes, glyph sets) hidden in this view; the others show where their own
    // `visible` flag (hidden everywhere, e.g. the input of a filter that replaces it) allows.
    std::unordered_set<uint64_t> hidden;
    // Views with this set follow each other's camera (the one the user moves leads).
    bool camera_linked = false;

    bool shows(uint64_t id, bool visible) const
    {
        return visible && !hidden.contains(id);
    }
};

} // namespace mesh_tools::viewer

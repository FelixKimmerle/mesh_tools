#pragma once

#include "render/camera.hpp"
#include "render/viewport_renderer.hpp"

#include <optional>
#include <span>

namespace mesh_tools::viewer
{

// From the nearest to the farthest thing in a view: distances along its axis (not from the eye).
struct DepthRange
{
    float near = 1.0f;
    float far = 1.0f;
};

// Where some rays all over the picture hit something: quick enough for every picture, but small things may slip through
// between them. The nearest and the farthest 2 % do not count: a corner right before the eye says little about a scene.
// None if there is only background.
std::optional<DepthRange> visible_depths(const Frustum& view, std::span<const DrawItem> items, float shrink);

} // namespace mesh_tools::viewer

#pragma once

namespace mesh_tools::viewer
{

struct RenderSettings;
class Camera;
class ViewportRenderer;
class VulkanContext;

// Display options of the 3D viewport, the exploded view and camera presets.
void draw_settings_panel(RenderSettings& settings, Camera& camera, const ViewportRenderer& renderer,
                         const VulkanContext& ctx);

// Camera preset buttons (Fit, +X ... -Z, Iso). Shared by the Settings panel and the viewport toolbar.
// `compact` uses short labels on one line.
void draw_camera_preset_buttons(Camera& camera, bool compact);

} // namespace mesh_tools::viewer

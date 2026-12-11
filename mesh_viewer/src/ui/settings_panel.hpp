#pragma once

namespace mesh_tools::viewer
{

struct AppSettings;
struct RenderSettings;
class ViewportRenderer;
class VulkanContext;

// Display options of the 3D viewport and the exploded view. Camera presets live in the
// View menu, the orientation gizmo and their shortcuts (F: fit, T: isometric).
// `app`: the settings of the whole application (null: not shown).
void draw_settings_panel(RenderSettings& settings, const ViewportRenderer& renderer, const VulkanContext& ctx,
                         AppSettings* app = nullptr);

} // namespace mesh_tools::viewer

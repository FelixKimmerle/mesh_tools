#pragma once

#include "render/camera.hpp"
#include "render/render_settings.hpp"
#include "render/viewport_renderer.hpp"
#include "scene/selection.hpp"
#include "ui/imgui_layer.hpp"
#include "vulkan/image_frame.hpp"

#include <chrono>
#include <cstdint>
#include <string>

namespace mesh_tools::viewer
{

class Scene;
class VulkanContext;

// One look at a scene: the camera and the display settings (edges, explode, lighting,
// labels...). The app has one; images and (later) multiple viewports have one each.
struct View
{
    Camera camera;
    RenderSettings settings;
};

// Lets the scene finish the background work `settings` needs (imports, per-cell geometry,
// filters, topology), so an image shows the final state. False if it took longer than `timeout`.
bool settle(Scene& scene, const RenderSettings& settings,
            std::chrono::milliseconds timeout = std::chrono::milliseconds(60000));

// Renders views of a scene to images without a window: the 3D view with the overlays of the
// app (color legends), through the same ImGui code path as the app's viewport.
//
// Owns an ImGui context: do not use while another ImGui context is current (the app's).
class OffscreenRenderer
{
  public:
    explicit OffscreenRenderer(const VulkanContext& ctx);

    // `view.camera` keeps its orientation; with `fit` it is first framed on the whole scene.
    // The exploded view is shown at its final gap (no animation). Layout of the image: `title`
    // (if any) centered in a band at the top, the legends in a strip at the right
    // (view.settings.legend == LegendPlacement::Side), the 3D view in the rest.
    RgbaImage render(Scene& scene, View& view, const Selection& selection, uint32_t width, uint32_t height,
                     bool fit = false, const std::string& title = {});

  private:
    // Construction order: the render pass, then ImGui (needs it), then the 3D view's target
    // (registers an ImGui texture).
    ImageFrame m_frame;
    ImGuiLayer m_imgui;
    ViewportRenderer m_renderer;
};

} // namespace mesh_tools::viewer

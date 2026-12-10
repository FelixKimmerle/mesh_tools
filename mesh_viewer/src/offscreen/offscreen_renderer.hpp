#pragma once

#include "render/camera.hpp"
#include "render/render_settings.hpp"
#include "render/view.hpp"
#include "render/viewport_renderer.hpp"
#include "scene/selection.hpp"
#include "ui/imgui_layer.hpp"
#include "vulkan/image_frame.hpp"

#include <chrono>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>
#include <string>

namespace mesh_tools::viewer
{

class Scene;
class VulkanContext;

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

    // Several views of the scene in a grid of `columns` (row by row), each tile laid out like a
    // single view (its 3D view and legend strip), under one `title`. The background is the
    // first view's.
    RgbaImage render(Scene& scene, std::span<View* const> views, int columns, const Selection& selection,
                     uint32_t width, uint32_t height, const std::string& title = {});

  private:
    // Construction order: the render pass, then ImGui (needs it); the views' targets are made
    // on demand (they register ImGui textures).
    const VulkanContext& m_ctx;
    ImageFrame m_frame;
    ImGuiLayer m_imgui;
    std::vector<std::unique_ptr<ViewportRenderer>> m_renderers; // one per tile
};

} // namespace mesh_tools::viewer

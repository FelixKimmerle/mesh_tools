#include "offscreen_renderer.hpp"

#include "scene/scene.hpp"
#include "ui/coloring_ui.hpp"

#include <imgui.h>

#include <thread>
#include <vector>

namespace mesh_tools::viewer
{

bool settle(Scene& scene, const RenderSettings& settings, std::chrono::milliseconds timeout)
{
    // A finished job is picked up by the next update(), which may start the next one (a filter
    // fed by another filter, the exploded geometry of a new output): wait for a few quiet ones.
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    int quiet = 0;
    while (quiet < 3)
    {
        scene.update(settings);
        quiet = scene.busy() ? 0 : quiet + 1;
        if (quiet == 0)
        {
            if (std::chrono::steady_clock::now() > deadline)
            {
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    return true;
}

OffscreenRenderer::OffscreenRenderer(const VulkanContext& ctx)
    : m_frame(ctx), m_imgui(ctx, m_frame.render_pass()), m_renderer(ctx)
{
}

RgbaImage OffscreenRenderer::render(Scene& scene, View& view, const Selection& selection, uint32_t width,
                                    uint32_t height, bool fit)
{
    RenderSettings& settings = view.settings;
    settings.explode.value = settings.explode.enabled ? settings.explode.gap : 0.0f; // no animation
    settle(scene, settings);

    Camera& camera = view.camera;
    if (const auto bounds = scene.bounds())
    {
        camera.set_scene_bounds(bounds->first, bounds->second);
    }
    if (fit)
    {
        camera.fit(false);
    }
    for (int i = 0; i < 100 && camera.update(1.0f); ++i)
    {
        // finish a camera animation started by the caller
    }
    m_renderer.resize(width, height);

    // The same overlays as the app's 3D view, over a window covering the whole image.
    const ImVec2 size{float(width), float(height)};
    m_imgui.begin_offscreen_frame(size.x, size.y);
    ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f));
    ImGui::SetNextWindowSize(size);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
    ImGui::Begin("##offscreen_view", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoSavedSettings |
                     ImGuiWindowFlags_NoInputs);
    ImGui::PopStyleVar(2);
    if (m_renderer.ready())
    {
        ImGui::GetWindowDrawList()->AddImage(m_renderer.texture_id(), ImVec2(0.0f, 0.0f), size);
    }
    draw_color_legends(scene, ImVec2(0.0f, 0.0f), size);
    ImGui::End();
    ImDrawData* draw_data = m_imgui.end_frame();

    const std::vector<DrawItem> items = scene.draw_items(settings);
    const std::vector<GlyphDrawItem> glyphs = scene.glyph_draw_items();
    const std::vector<HighlightItem> highlight = scene.highlight_items(selection, settings);
    return m_frame.render(
        width, height, draw_data,
        [&](VkCommandBuffer cb) { m_renderer.record(cb, camera, items, glyphs, highlight, settings); },
        settings.background);
}

} // namespace mesh_tools::viewer

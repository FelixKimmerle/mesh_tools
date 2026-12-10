#include "offscreen_renderer.hpp"

#include "scene/scene.hpp"
#include "ui/color_legend.hpp"

#include <imgui.h>

#include <cmath>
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
                                    uint32_t height, bool fit, const std::string& title)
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

    // Layout (text measuring needs the frame): title band, legend strip, the 3D view.
    const auto& bg = settings.background;
    // dark text on light or (mostly) transparent backgrounds: papers are white
    const bool light = 0.2126f * bg[0] + 0.7152f * bg[1] + 0.0722f * bg[2] > 0.5f || bg[3] < 0.5f;
    const float line = ImGui::GetTextLineHeight();
    const float title_h = title.empty() ? 0.0f : std::floor(line * 2.0f);
    const float strip = settings.legend == LegendPlacement::Side
                            ? std::floor(std::min(color_legends_width(scene, size.y - title_h), size.x * 0.5f))
                            : 0.0f;
    const ImVec2 view_min(0.0f, title_h);
    const ImVec2 view_max(size.x - strip, size.y);
    m_renderer.resize(uint32_t(view_max.x - view_min.x), uint32_t(view_max.y - view_min.y));

    ImDrawList* dl = ImGui::GetWindowDrawList(); // the 3D view itself is copied in (ImageFrame::Underlay)
    if (!title.empty())
    {
        const ImVec2 t = ImGui::CalcTextSize(title.c_str());
        dl->AddText(ImVec2(std::max(0.0f, (size.x - t.x) * 0.5f), (title_h - t.y) * 0.5f),
                    light ? IM_COL32(20, 20, 20, 255) : IM_COL32(235, 235, 235, 255), title.c_str());
    }
    if (settings.legend == LegendPlacement::Overlay)
    {
        draw_color_legends(scene, view_min, view_max, /*overlay=*/true);
    }
    else if (strip > 0.0f)
    {
        draw_color_legends(scene, ImVec2(view_max.x, view_min.y), ImVec2(size.x, size.y), /*overlay=*/false, light);
    }
    ImGui::End();
    ImDrawData* draw_data = m_imgui.end_frame();

    const std::vector<DrawItem> items = scene.draw_items(settings);
    const std::vector<GlyphDrawItem> glyphs = scene.glyph_draw_items();
    const std::vector<HighlightItem> highlight = scene.highlight_items(selection, settings);
    FrameUnderlay view_image;
    if (m_renderer.ready())
    {
        const Eigen::Vector2f s = m_renderer.size();
        view_image = {m_renderer.image(), {uint32_t(s.x()), uint32_t(s.y())}, {int32_t(view_min.x), int32_t(view_min.y)}};
    }
    return m_frame.render(
        width, height, draw_data,
        [&](VkCommandBuffer cb) { m_renderer.record(cb, camera, items, glyphs, highlight, settings); },
        settings.background, view_image);
}

} // namespace mesh_tools::viewer

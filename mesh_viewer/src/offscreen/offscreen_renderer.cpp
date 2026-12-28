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
    : m_ctx(ctx), m_frame(ctx), m_imgui(ctx, m_frame.render_pass())
{
}

RgbaImage OffscreenRenderer::render(Scene& scene, View& view, const Selection& selection, uint32_t width,
                                    uint32_t height, bool fit, const std::string& title)
{
    if (fit)
    {
        if (const auto bounds = scene.bounds(&view))
        {
            view.camera.set_scene_bounds(bounds->first, bounds->second);
        }
        view.camera.fit(false);
    }
    View* views[] = {&view};
    return render(scene, views, 1, selection, width, height, title);
}

RgbaImage OffscreenRenderer::render(Scene& scene, std::span<View* const> views, int columns,
                                    const Selection& selection, uint32_t width, uint32_t height,
                                    const std::string& title)
{
    columns = std::max(columns, 1);
    const int rows = int((views.size() + size_t(columns) - 1) / size_t(columns));
    // Finish explode animation (instant gap) and merge settings for background work.
    std::vector<const View*> const_views;
    const_views.reserve(views.size());
    for (View* view : views)
    {
        RenderSettings& s = view->settings;
        s.explode.value = s.explode.enabled ? s.explode.gap : 0.0f;
        const_views.push_back(view);
    }
    settle(scene, merge_view_settings(const_views));
    scene.sync_views(views);
    for (View* view : views)
    {
        if (const auto bounds = scene.bounds_or_all(view))
        {
            view->camera.set_scene_bounds(bounds->first, bounds->second);
        }
        for (int i = 0; i < 100 && view->camera.update(1.0f); ++i)
        {
            // finish a camera animation started by the caller
        }
    }
    while (m_renderers.size() < views.size())
    {
        m_renderers.push_back(std::make_unique<ViewportRenderer>(m_ctx));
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

    // Layout (text measuring needs the frame): title band, then per tile its 3D view and legend strip.
    const auto& bg = views.front()->settings.background;
    // dark text on light or (mostly) transparent backgrounds: papers are white
    const bool light = 0.2126f * bg[0] + 0.7152f * bg[1] + 0.0722f * bg[2] > 0.5f || bg[3] < 0.5f;
    const float line = ImGui::GetTextLineHeight();
    const float title_h = title.empty() ? 0.0f : std::floor(line * 2.0f);
    ImDrawList* dl = ImGui::GetWindowDrawList(); // the 3D views themselves are copied in (FrameUnderlay)
    if (!title.empty())
    {
        const ImVec2 t = ImGui::CalcTextSize(title.c_str());
        dl->AddText(ImVec2(std::max(0.0f, (size.x - t.x) * 0.5f), (title_h - t.y) * 0.5f),
                    light ? IM_COL32(20, 20, 20, 255) : IM_COL32(235, 235, 235, 255), title.c_str());
    }
    const float tile_w = std::floor(size.x / float(columns));
    const float tile_h = std::floor((size.y - title_h) / float(rows));
    // Measure side legend strips first so every 3D view in a row gets the exact same width
    // (preventing a wider legend label in one tile from shrinking its 3D object).
    std::vector<float> strips(views.size(), 0.0f);
    for (size_t i = 0; i < views.size(); ++i)
    {
        if (views[i]->settings.legend == LegendPlacement::Side)
        {
            strips[i] = std::floor(std::min(color_legends_width(scene, *views[i], tile_h), tile_w * 0.5f));
        }
    }
    std::vector<ImVec2> view_mins(views.size());
    for (int r = 0; r < rows; ++r)
    {
        const size_t row_begin = size_t(r * columns);
        const size_t row_end = std::min(views.size(), size_t((r + 1) * columns));
        float row_strips = 0.0f;
        for (size_t i = row_begin; i < row_end; ++i)
        {
            row_strips += strips[i];
        }
        const float view_w = std::floor(std::max(1.0f, (size.x - row_strips) / float(columns)));
        float x = 0.0f;
        const float y = title_h + float(r) * tile_h;
        for (size_t i = row_begin; i < row_end; ++i)
        {
            const View& view = *views[i];
            const RenderSettings& settings = view.settings;
            const float strip = strips[i];
            const ImVec2 view_min(x, y);
            const ImVec2 view_max(x + view_w, y + tile_h);
            const ImVec2 tile_max(view_max.x + strip, view_max.y);
            m_renderers[i]->resize(uint32_t(std::max(1.0f, view_max.x - view_min.x)),
                                   uint32_t(std::max(1.0f, view_max.y - view_min.y)));
            views[i]->camera.set_aspect(std::max(1.0f, view_max.x - view_min.x) /
                                        std::max(1.0f, view_max.y - view_min.y));
            view_mins[i] = view_min;
            if (is_overlay_legend(settings.legend))
            {
                draw_color_legends(scene, view, view_min, view_max, /*overlay=*/true);
            }
            else if (strip > 0.0f)
            {
                draw_color_legends(scene, view, ImVec2(view_max.x, view_min.y), tile_max, /*overlay=*/false, light);
            }
            x = tile_max.x;
        }
    }
    ImGui::End();
    ImDrawData* draw_data = m_imgui.end_frame();

    std::vector<ViewDrawLists> lists;
    lists.reserve(views.size());
    std::vector<FrameUnderlay> underlays;
    for (size_t i = 0; i < views.size(); ++i)
    {
        lists.push_back(scene.draw_lists(*views[i], selection));
        if (m_renderers[i]->ready())
        {
            const Eigen::Vector2f s = m_renderers[i]->size();
            underlays.push_back({m_renderers[i]->image(),
                                 {uint32_t(s.x()), uint32_t(s.y())},
                                 {int32_t(view_mins[i].x), int32_t(view_mins[i].y)}});
        }
    }
    return m_frame.render(
        width, height, draw_data,
        [&](VkCommandBuffer cb) {
            for (size_t i = 0; i < views.size(); ++i)
            {
                ViewportRenderer& renderer = *m_renderers[i];
                renderer.record(cb, views[i]->camera.frustum(renderer.aspect()), lists[i].items, lists[i].glyphs,
                                lists[i].highlight, views[i]->settings, lists[i].marks);
            }
        },
        bg, underlays);
}

} // namespace mesh_tools::viewer

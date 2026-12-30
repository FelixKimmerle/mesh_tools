// The part of Application that runs by itself: what the command line asks for once the files are loaded, screenshots
// and benchmarks.

#include "application.hpp"

#include "platform/paths.hpp"
#include "render/png.hpp"
#include "viewer_log.hpp"

#include <imgui.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <format>
#include <utility>

namespace mesh_tools::viewer
{

void Application::apply_pending_cli_actions(const std::vector<ObjectId>& added)
{
    // --compare: a loaded file shows only in its own view
    for (ObjectId id : added)
    {
        const SceneObject* obj = m_scene->find(id);
        for (size_t f = 0; obj && f < m_compare_files.size() && f < m_views.size(); ++f)
        {
            if (std::filesystem::path(m_compare_files[f]).filename() == obj->source.filename())
            {
                for (size_t v = 0; v < m_views.size(); ++v)
                {
                    if (v != f)
                    {
                        m_views[v].view->hidden.insert(id);
                    }
                }
                break;
            }
        }
    }
    if (!m_first_loaded && !added.empty())
    {
        m_first_loaded = added.front();
        if (SceneObject* obj = m_scene->find(m_first_loaded))
        {
            if (m_lock_color_range && obj->time_series)
            {
                m_scene->set_lock_color_range(m_first_loaded, true);
            }
            for (const uint64_t cell_id : std::exchange(m_pending_select_cells, {}))
            {
                if (obj->mesh && !obj->mesh->cell_blocks.empty() &&
                    cell_id < proc::num_cells(obj->mesh->cell_blocks[0]))
                {
                    m_selection.items.push_back(SelectionItem::make_cell(m_first_loaded, 0, cell_id));
                }
                else
                {
                    viewer_log.warning("{}: --select-cell {} out of range", obj->name, cell_id);
                }
            }
        }
    }
    if (m_first_loaded && !m_pending_color.empty())
    {
        if (SceneObject* obj = m_scene->find(m_first_loaded))
        {
            if (const FieldInfo* f = obj->info.find_field(true, m_pending_color))
            {
                obj->set_color_by(FieldAssociation::Point, f->name, f->components == 1 ? 0 : magnitude_component);
            }
            else if (const FieldInfo* cf = obj->info.find_field(false, m_pending_color))
            {
                obj->set_color_by(FieldAssociation::Cell, cf->name, cf->components == 1 ? 0 : magnitude_component);
            }
            else
            {
                viewer_log.warning("{}: --color field '{}' not found", obj->name, m_pending_color);
            }
        }
        m_pending_color.clear();
    }
    // --harmonic after --color, so the fixed range is the one of the colored field
    if (m_first_loaded && m_pending_harmonic > 0 && m_pending_color.empty())
    {
        if (SceneObject* obj = m_scene->find(m_first_loaded))
        {
            if (!m_scene->animate_harmonic(m_first_loaded, m_pending_harmonic))
            {
                viewer_log.warning("{}: --harmonic: no complex fields to animate", obj->name);
            }
            else if (m_pending_step || !m_batch_screenshot.empty())
            {
                obj->time_series->playing = false; // a scripted step / screenshot shows one step
                m_scene->timeline().playing = false;
            }
        }
        m_pending_harmonic = 0;
    }
    advance_filter_chain(added);
    // Apply --step once the initial mesh and any chained filters have run at least once, so switching
    // to step > 0 exercises the live step-change + downstream filter re-run path.
    const FilterNode* last_filter = m_chain_filter ? m_scene->find_filter(m_chain_filter) : nullptr;
    const bool chain_done = !last_filter || (!last_filter->running() && !last_filter->ran_input_versions.empty());
    if (m_pending_step && m_first_loaded && m_filter_chain.empty() && chain_done && !m_scene->busy())
    {
        const size_t step = *m_pending_step;
        m_pending_step.reset();
        if (SceneObject* obj = m_scene->find(m_first_loaded); obj && obj->has_time_series())
        {
            if (m_lock_color_range)
            {
                m_scene->set_lock_color_range(m_first_loaded, true, view_pointers());
            }
            if (m_scene->set_time_step(m_first_loaded, step))
            {
                m_settled_frames = 0;
            }
        }
    }
}

bool Application::is_settled(bool animating) const
{
    return !animating && m_parallax->settled() && !m_stereo->moving() && m_headset->settled() && !m_scene->busy() &&
           !m_fit_pending && m_filter_chain.empty() && m_pending_zoom == 0.0f && !m_pending_focus && !m_pending_step.has_value() &&
           m_pending_color.empty();
}

void Application::update_benchmark(bool animating, const std::array<double, Benchmark::num_phases>& phase_ms,
                                   double frame_ms)
{
    if (!m_benchmark)
    {
        return;
    }
    if (!m_benchmark_running)
    {
        // Start once everything is loaded, like the batch screenshot.
        m_benchmark_settled = is_settled(animating) ? m_benchmark_settled + 1 : 0;
        if (m_benchmark_settled >= 10)
        {
            m_benchmark_running = true;
        }
        return;
    }
    m_benchmark->add_frame(phase_ms, frame_ms, active().renderer->gpu_timer());
    if (!m_benchmark->finished())
    {
        return;
    }
    size_t triangles = 0;
    for (const DrawItem& item : m_scene->draw_items(*active().view))
    {
        if (item.faces)
        {
            triangles += item.faces->triangle_count();
        }
    }
    const Eigen::Vector2f view = active().renderer->size();
    m_benchmark->report(std::format("{}x{} px, {} triangles{}{}{}", int(view.x()), int(view.y()), triangles,
                                    settings().explode.enabled ? ", exploded" : "",
                                    settings().show_nodes ? ", nodes" : "",
                                    settings().labels.needs_topology() ? ", labels" : ""));
    m_benchmark.reset();
    m_window.request_close();
}

void Application::handle_screenshots(bool animating)
{
    // A capture requested last frame: the window image of the frame just rendered.
    if (auto capture = take_capture())
    {
        save_screenshot(*capture, m_screenshot_path);
        m_parallax->save_captures(m_screenshot_path);
        m_headset->save_pictures(m_screenshot_path);
        if (m_screenshot_quit)
        {
            m_window.request_close();
        }
        return;
    }
    if (m_screenshot_requested)
    {
        m_screenshot_requested = false;
        const auto now = std::chrono::system_clock::now();
        const auto dir = screenshot_dir();
        std::filesystem::create_directories(dir);
        m_screenshot_path =
            dir / std::format("mesh_viewer_{:%Y-%m-%d_%H-%M-%S}.png", std::chrono::floor<std::chrono::seconds>(now));
        request_capture();
    }
    if (m_batch_screenshot.empty() || m_screenshot_quit)
    {
        return;
    }
    // Some time after everything settled: the last results are uploaded and drawn, and the
    // mesh has come into view (frames alone are too short at a few hundred FPS).
    const bool settled = is_settled(animating);
    const auto now = std::chrono::steady_clock::now();
    if (settled && m_settled_frames == 0)
    {
        m_settled_since = now;
    }
    m_settled_frames = settled ? m_settled_frames + 1 : 0;
    if (m_settled_frames < 5 || now - m_settled_since < std::chrono::duration<double>(0.15 + m_screenshot_delay))
    {
        return;
    }
    m_screenshot_path = m_batch_screenshot;
    m_screenshot_quit = true;
    request_capture();
}

void Application::advance_filter_chain(const std::vector<ObjectId>& added)
{
    if (m_filter_chain.empty())
    {
        return;
    }
    if (!m_chain_input && !m_chain_filter && !added.empty())
    {
        m_chain_input = added.front(); // the first loaded mesh
    }
    if (const FilterNode* last = m_scene->find_filter(m_chain_filter))
    {
        m_chain_input = last->outputs.empty() ? 0 : last->outputs.front(); // 0 until it has run
    }
    if (!m_chain_input)
    {
        return;
    }
    m_chain_filter = m_scene->add_filter(m_filter_chain.front(), m_chain_input);
    m_chain_input = 0;
    m_filter_chain.erase(m_filter_chain.begin());
    if (!m_chain_filter)
    {
        m_filter_chain.clear(); // unknown type (logged): stop the chain
    }
}

void Application::request_capture()
{
    if (m_swapchain)
    {
        m_swapchain->request_capture();
        m_parallax->request_captures();
    }
    else
    {
        m_offscreen_capture_requested = true;
    }
}

std::optional<Swapchain::Capture> Application::take_capture()
{
    if (m_swapchain)
    {
        return m_swapchain->take_capture();
    }
    return std::exchange(m_offscreen_capture, std::nullopt);
}

void Application::save_screenshot(const Swapchain::Capture& capture, const std::filesystem::path& path)
{
    // The 3D view with its overlays (labels, legends, toolbar): crop the window image to it.
    const ImVec2 scale = ImGui::GetIO().DisplayFramebufferScale;
    const ImVec2 window = ImGui::GetMainViewport()->Pos;
    if (m_screenshot_window && path == m_batch_screenshot)
    {
        if (write_png(path, capture.width, capture.height, capture.rgba))
        {
            viewer_log.info("Screenshot saved: {}", path.string());
        }
        return;
    }
    const ViewSlot& v = active(); // the 3D view focused last
    const int x0 = std::clamp(int((v.origin.x() - window.x) * scale.x), 0, int(capture.width));
    const int y0 = std::clamp(int((v.origin.y() - window.y) * scale.y), 0, int(capture.height));
    const float width = v.size.x() + v.legend_strip; // the 3D view with its legend strip
    const int x1 = std::clamp(int((v.origin.x() + width - window.x) * scale.x), x0, int(capture.width));
    const int y1 = std::clamp(int((v.origin.y() + v.size.y() - window.y) * scale.y), y0, int(capture.height));
    std::vector<uint8_t> pixels;
    pixels.reserve(size_t(x1 - x0) * size_t(y1 - y0) * 4);
    for (int y = y0; y < y1; ++y)
    {
        const auto row = capture.rgba.begin() + (size_t(y) * capture.width + x0) * 4;
        pixels.insert(pixels.end(), row, row + size_t(x1 - x0) * 4);
    }
    if (!pixels.empty() && write_png(path, uint32_t(x1 - x0), uint32_t(y1 - y0), pixels))
    {
        viewer_log.info("Screenshot saved: {}", path.string());
    }
    else
    {
        viewer_log.error("Screenshot failed: {}", path.string());
    }
}

} // namespace mesh_tools::viewer

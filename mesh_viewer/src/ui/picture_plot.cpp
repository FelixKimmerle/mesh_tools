#include "picture_plot.hpp"

#include "immersive/headset/picture_times.hpp"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <format>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

using headset::PictureTime;
using headset::PictureTimes;

namespace
{

constexpr ImU32 cpu_color = IM_COL32(86, 156, 235, 255);
constexpr ImU32 gpu_color = IM_COL32(238, 168, 60, 255);
constexpr ImU32 window_color = IM_COL32(172, 118, 222, 255);
constexpr ImU32 late_color = IM_COL32(232, 74, 66, 255);
constexpr ImU32 limit_color = IM_COL32(235, 238, 240, 150);

void legend(ImU32 color, const std::string& text, bool first = false)
{
    const float size = 0.7f * ImGui::GetFontSize(), line = ImGui::GetTextLineHeight();
    if (!first)
    {
        const float gap = 1.2f * ImGui::GetFontSize();
        const float wide = size + 0.35f * ImGui::GetFontSize() + ImGui::CalcTextSize(text.c_str()).x;
        ImGui::SameLine(0.0f, gap);
        if (ImGui::GetContentRegionAvail().x < wide)
        {
            ImGui::NewLine();
        }
    }
    const ImVec2 at = ImGui::GetCursorScreenPos();
    const float y = at.y + 0.5f * (line - size);
    ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(at.x, y), ImVec2(at.x + size, y + size), color, 0.2f * size);
    ImGui::Dummy(ImVec2(size, line));
    ImGui::SameLine(0.0f, 0.35f * ImGui::GetFontSize());
    ImGui::TextUnformatted(text.c_str());
}

} // namespace

void picture_plot(const PictureTimes& times, float height)
{
    const ImVec2 from = ImGui::GetCursorScreenPos();
    const ImVec2 size(std::max(ImGui::GetContentRegionAvail().x, 1.0f), height);
    ImGui::Dummy(size);
    const ImVec2 to(from.x + size.x, from.y + size.y);
    ImDrawList* const list = ImGui::GetWindowDrawList();
    list->AddRectFilled(from, to, IM_COL32(0, 0, 0, 90), 3.0f);

    // Columns of a few pixels, the last one on the right. Several pictures in a column: the longest of them.
    const float wide = std::max(1.0f, std::round(0.08f * ImGui::GetFontSize()));
    struct Column
    {
        double cpu = 0.0, gpu = 0.0, window = 0.0;
        bool late = false;
    };
    std::vector<Column> columns(size_t(std::max(1.0f, size.x / wide)));
    const double ms_per_column = 1e3 * PictureTimes::seconds / double(columns.size());
    double ago = 0.0, cpu = 0.0, gpu = 0.0, window = 0.0;
    int windows = 0;
    for (auto t = times.recent().rbegin(); t != times.recent().rend(); ++t)
    {
        // (a picture lasts until the next one: no gaps)
        const auto first = size_t(ago / ms_per_column), last = size_t((ago + 0.999 * t->interval_ms) / ms_per_column);
        for (size_t i = first; i <= last && i < columns.size(); ++i)
        {
            Column& c = columns[columns.size() - 1 - i];
            if (t->cpu_ms + t->gpu_ms + t->window_ms() > c.cpu + c.gpu + c.window)
            {
                c.cpu = t->cpu_ms;
                c.gpu = t->gpu_ms;
                c.window = t->window_ms();
            }
            c.late |= t->late && i == first;
        }
        ago += t->interval_ms;
        cpu += t->cpu_ms;
        gpu += t->gpu_ms;
        window += t->window_ms();
        windows += t->window_ms() > 0.0 ? 1 : 0;
    }
    const size_t count = times.recent().size();
    const double period = count ? times.recent().back().period_ms : 0.0;
    if (period > 0.0)
    {
        const double top = 1.5 * period; // of the plot; more is cut off
        const auto y_of = [&](double ms) { return to.y - float(std::min(ms / top, 1.0)) * size.y; };
        for (size_t i = 0; i < columns.size(); ++i)
        {
            const Column& c = columns[i];
            const float x = from.x + float(i) * wide, middle = y_of(c.cpu), eyes = y_of(c.cpu + c.gpu),
                        end = y_of(c.cpu + c.gpu + c.window);
            if (c.late)
            {
                list->AddRectFilled(ImVec2(x, from.y), ImVec2(x + std::max(wide, 2.0f), end), late_color);
            }
            if (c.cpu + c.gpu + c.window > 0.0)
            {
                list->AddRectFilled(ImVec2(x, middle), ImVec2(x + wide, to.y), cpu_color);
                list->AddRectFilled(ImVec2(x, eyes), ImVec2(x + wide, middle), gpu_color);
                list->AddRectFilled(ImVec2(x, end), ImVec2(x + wide, eyes), window_color);
            }
        }
        const float limit = y_of(period);
        list->AddLine(ImVec2(from.x, limit), ImVec2(to.x, limit), limit_color, std::max(1.0f, 0.5f * wide));
        const std::string text = std::format("{:.1f} ms for a picture", period);
        const float pad = 0.3f * ImGui::GetFontSize();
        const ImVec2 at(from.x + pad, limit - ImGui::GetTextLineHeight() - 0.5f * pad);
        list->AddText(at, limit_color, text.c_str());
    }
    const double n = std::max<double>(1.0, double(count));
    legend(cpu_color, std::format("processor {:.1f} ms", cpu / n), true);
    legend(gpu_color, std::format("graphics card {:.1f} ms", gpu / n));
    if (windows > 0)
    {
        legend(window_color, std::format("monitor {:.1f} ms", window / windows));
    }
    legend(late_color, std::format("{} late in {:.0f} s", times.late(), PictureTimes::seconds));
}

} // namespace mesh_tools::viewer

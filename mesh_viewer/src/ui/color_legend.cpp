#include "color_legend.hpp"

#include "coloring_ui.hpp"
#include "pipeline/filters.hpp"
#include "render/color_map.hpp"
#include "scene/scene.hpp"

#include <algorithm>
#include <cmath>
#include <format>

namespace mesh_tools::viewer
{

namespace
{

// "⁻¹²" for -12.
std::string superscript(int n)
{
    static const char* digits[] = {"⁰", "¹", "²", "³", "⁴", "⁵", "⁶", "⁷", "⁸", "⁹"};
    std::string out = n < 0 ? "⁻" : "";
    for (char c : std::to_string(std::abs(n)))
    {
        out += digits[c - '0'];
    }
    return out;
}

// One color legend: its text and size, laid out before drawing.
struct Legend
{
    // a box of marked sets instead (color swatch + label each), when not empty
    std::vector<std::pair<std::array<float, 4>, std::string>> entries;
    size_t color_map = 0;  // index into color_map_presets()
    std::string name;      // the field
    std::string qualifier; // "(Real, Magnitude)", may be empty
    LegendTicks ticks;
    double lo = 0.0, hi = 1.0;
    bool nan = false;
    ImVec2 size;
    ImVec2 pos; // top left
};

struct Metrics
{
    float scale, line, bar_w, margin, gap, max_text;
};

Metrics metrics()
{
    const float scale = ImGui::GetFontSize() / 13.0f;
    return {scale, ImGui::GetTextLineHeight(), 12.0f * scale, 8.0f * scale, 6.0f * scale,
            11.0f * ImGui::GetFontSize()};
}

// `text` cut to `max_w` pixels with "..." at the end.
std::string ellipsized(std::string text, float max_w)
{
    if (ImGui::CalcTextSize(text.c_str()).x <= max_w)
    {
        return text;
    }
    while (!text.empty() && ImGui::CalcTextSize((text + "...").c_str()).x > max_w)
    {
        // drop a whole UTF-8 character
        do
        {
            text.pop_back();
        } while (!text.empty() && (static_cast<unsigned char>(text.back()) & 0xC0) == 0x80);
        if (!text.empty() && (static_cast<unsigned char>(text.back()) & 0x80))
        {
            text.pop_back();
        }
    }
    return text + "...";
}

bool shown(const SceneObject& obj, const View& view)
{
    const ColorBy& c = view.color_of(obj.id, obj.color);
    return view.shows(obj.id, obj.visible) && c.active() && c.show_legend;
}

// Arrows colored by their magnitude get a legend too.
bool shown(const GlyphObject& g, const View& view)
{
    return view.shows(g.id, g.visible) && g.data && g.style.color_by_magnitude && g.style.show_legend;
}

// Height of the color bar: shorter when several legends share the height.
float bar_height(const Scene& scene, const View& view, float area_h, bool overlay, const Metrics& m)
{
    const auto count = std::max<ptrdiff_t>(
        1, std::count_if(scene.objects().begin(), scene.objects().end(), [&](const auto& o) { return shown(*o, view); }) +
               std::count_if(scene.glyph_objects().begin(), scene.glyph_objects().end(),
                             [&](const auto& g) { return shown(*g, view); }));
    const float budget = (overlay && count > 1) ? 0.78f : 0.9f;
    const float overhead = (count > 1 ? 5.0f : 3.0f) * m.line + 3.0f * m.margin;
    const float share = area_h * budget / float(count) - overhead;
    return std::clamp(std::min(area_h * 0.6f, share), 65.0f * m.scale, 260.0f * m.scale);
}

std::vector<Legend> build_legends(const Scene& scene, const View& view, float bar_h, const Metrics& m)
{
    std::vector<Legend> legends;
    for (const auto& obj_ptr : scene.objects())
    {
        const SceneObject& obj = *obj_ptr;
        if (!shown(obj, view))
        {
            continue;
        }
        const ColorBy& c = view.color_of(obj.id, obj.color);
        const FieldInfo* info = obj.info.find_field(*c.association == FieldAssociation::Point, c.field);
        Legend l;
        l.color_map = c.color_map;
        l.lo = c.range.valid() ? c.range.min : 0.0;
        l.hi = c.range.valid() ? c.range.max : 1.0;
        l.ticks = legend_ticks(l.lo, l.hi, std::clamp(int(bar_h / (2.2f * m.line)) + 1, 2, 6));
        l.nan = info && info->ranges.magnitude.non_finite > 0;
        const std::string details = info ? color_by_details(c, info->components, info->complex) : std::string();

        float labels_w = 0.0f;
        for (const auto& label : l.ticks.labels)
        {
            labels_w = std::max(labels_w, ImGui::CalcTextSize(label.c_str()).x);
        }
        const float bar_and_labels = m.bar_w + m.gap + labels_w;
        const float text_w = std::max(bar_and_labels, m.max_text);
        l.name = ellipsized(c.field, text_w);
        l.qualifier = details.empty() ? std::string() : ellipsized("(" + details + ")", text_w);
        float content_w = std::max(bar_and_labels, ImGui::CalcTextSize(l.name.c_str()).x);
        float text_h = m.line;
        for (const std::string* extra : {&l.qualifier, &l.ticks.exponent})
        {
            if (!extra->empty())
            {
                content_w = std::max(content_w, ImGui::CalcTextSize(extra->c_str()).x);
                text_h += m.line;
            }
        }
        const float nan_h = l.nan ? m.line * 1.3f : 0.0f;
        l.size = ImVec2(content_w + 2.0f * m.margin, text_h + 0.6f * m.line + bar_h + nan_h + 2.0f * m.margin);
        legends.push_back(std::move(l));
    }
    // arrows colored by magnitude: "|field|", their color map and range
    for (const auto& g_ptr : scene.glyph_objects())
    {
        const GlyphObject& g = *g_ptr;
        if (!shown(g, view))
        {
            continue;
        }
        std::string field = g.name;
        if (const FilterNode* f = scene.find_filter(g.producer))
        {
            if (const auto p = glyph_parameters(*f->filter); p && !p->field.empty())
            {
                field = p->field;
            }
        }
        Legend l;
        l.color_map = g.style.color_map;
        const ValueRange r = g.style.range.valid() ? g.style.range : ValueRange{};
        l.lo = r.valid() ? r.min : double(g.data->min_magnitude);
        l.hi = r.valid() ? r.max : double(g.data->max_magnitude);
        l.ticks = legend_ticks(l.lo, l.hi, std::clamp(int(bar_h / (2.2f * m.line)) + 1, 2, 6));
        float labels_w = 0.0f;
        for (const auto& label : l.ticks.labels)
        {
            labels_w = std::max(labels_w, ImGui::CalcTextSize(label.c_str()).x);
        }
        const float bar_and_labels = m.bar_w + m.gap + labels_w;
        const float text_w = std::max(bar_and_labels, m.max_text);
        l.name = ellipsized("|" + field + "|", text_w);
        l.qualifier = ellipsized("(arrows)", text_w);
        float content_w = std::max({bar_and_labels, ImGui::CalcTextSize(l.name.c_str()).x,
                                    ImGui::CalcTextSize(l.qualifier.c_str()).x});
        float text_h = 2.0f * m.line;
        if (!l.ticks.exponent.empty())
        {
            content_w = std::max(content_w, ImGui::CalcTextSize(l.ticks.exponent.c_str()).x);
            text_h += m.line;
        }
        l.size = ImVec2(content_w + 2.0f * m.margin, text_h + 0.6f * m.line + bar_h + 2.0f * m.margin);
        legends.push_back(std::move(l));
    }
    // labelled marked nodes / edges / cells shown in this view: one box with an entry each
    Legend marks;
    float marks_w = 0.0f;
    for (const auto& set : scene.mark_sets())
    {
        if (set->label.empty() || !view.shows(set->id, set->visible))
        {
            continue;
        }
        const std::string label = ellipsized(set->label, 9.0f * ImGui::GetFontSize());
        marks_w = std::max(marks_w, m.line + m.gap + ImGui::CalcTextSize(label.c_str()).x);
        marks.entries.emplace_back(set->color, label);
    }
    if (!marks.entries.empty())
    {
        marks.size = ImVec2(marks_w + 2.0f * m.margin, float(marks.entries.size()) * m.line + 2.0f * m.margin);
        legends.insert(legends.begin(), std::move(marks)); // at the bottom of the stack
    }
    return legends;
}

// Places the legends in columns anchored to the requested corner (overlay) or centered vertically
// from `anchor_x` going left (strip). Returns the left edge of the result (used for strip width).
float place(std::vector<Legend>& legends, float anchor_x, float top, float bottom, bool overlay, bool align_top,
            bool align_left, const Metrics& m)
{
    float left = anchor_x;
    float x = anchor_x;
    size_t i = 0;
    while (i < legends.size())
    {
        // one column: as many as fit into the height
        size_t end = i;
        float height = 0.0f, width = 0.0f;
        while (end < legends.size() && (end == i || height + m.margin + legends[end].size.y <= bottom - top))
        {
            height += (end == i ? 0.0f : m.margin) + legends[end].size.y;
            width = std::max(width, legends[end].size.x);
            ++end;
        }
        const float col_x = align_left ? x : x - width;
        if (overlay && align_top)
        {
            float y = top;
            for (size_t k = i; k < end; ++k)
            {
                legends[k].size.x = width;
                legends[k].pos = ImVec2(col_x, y);
                y += legends[k].size.y + m.margin;
            }
        }
        else
        {
            float y = overlay ? bottom : bottom - std::max(0.0f, (bottom - top - height) * 0.5f);
            for (size_t k = i; k < end; ++k)
            {
                legends[k].size.x = width; // one width per column: the boxes line up on both sides
                y -= legends[k].size.y;
                legends[k].pos = ImVec2(col_x, y);
                y -= m.margin;
            }
        }
        left = std::min(left, col_x);
        x = align_left ? col_x + width + m.margin : col_x - m.margin;
        i = end;
    }
    return left;
}

void draw_legend(ImDrawList* dl, const Legend& l, float bar_h, bool box, bool light, const Metrics& m)
{
    const ImVec2 min = l.pos;
    const ImVec2 max(min.x + l.size.x, min.y + l.size.y);
    if (box)
    {
        dl->AddRectFilled(min, max, IM_COL32(0, 0, 0, 140), 4.0f * m.scale);
    }
    const ImU32 bright = light ? IM_COL32(20, 20, 20, 255) : IM_COL32(235, 235, 235, 255);
    const ImU32 dim = light ? IM_COL32(80, 80, 80, 255) : IM_COL32(175, 175, 175, 255);
    const ImU32 ink = light ? IM_COL32(40, 40, 40, 255) : IM_COL32(220, 220, 220, 255);
    // Everything right-aligned: the bars of all legends line up at the right edge, whatever the
    // length of the titles or numbers (numbers left of the bar).
    const float right = max.x - m.margin;
    auto text_right = [&](float y, ImU32 color, const std::string& text) {
        dl->AddText(ImVec2(right - ImGui::CalcTextSize(text.c_str()).x, y), color, text.c_str());
    };
    if (!l.entries.empty())
    {
        float ey = min.y + m.margin;
        for (const auto& [color, label] : l.entries)
        {
            const float s = m.line * 0.7f;
            const ImVec2 sw(right - s, ey + (m.line - s) * 0.5f);
            dl->AddRectFilled(sw, ImVec2(sw.x + s, sw.y + s),
                              ImGui::ColorConvertFloat4ToU32(ImVec4(color[0], color[1], color[2], 1.0f)), 2.0f);
            dl->AddText(ImVec2(right - m.line - m.gap - ImGui::CalcTextSize(label.c_str()).x, ey), bright,
                        label.c_str());
            ey += m.line;
        }
        return;
    }
    float y = min.y + m.margin;
    text_right(y, bright, l.name);
    y += m.line;
    for (const std::string* extra : {&l.qualifier, &l.ticks.exponent})
    {
        if (!extra->empty())
        {
            text_right(y, dim, *extra);
            y += m.line;
        }
    }
    y += 0.6f * m.line;

    const auto presets = color_map_presets();
    const ColorMap& map = presets[std::min(l.color_map, presets.size() - 1)];
    const ImVec2 bar_min(right - m.bar_w, y);
    const ImVec2 bar_max(right, y + bar_h);
    draw_color_map_gradient(dl, bar_min, bar_max, map, true);
    dl->AddRect(bar_min, bar_max, light ? IM_COL32(60, 60, 60, 160) : IM_COL32(200, 200, 200, 160));
    // a label right-aligned left of the bar, vertically centered on `cy`
    auto label_left = [&](float cy, const std::string& text) {
        dl->AddText(ImVec2(bar_min.x - m.gap - ImGui::CalcTextSize(text.c_str()).x, cy - m.line * 0.5f), ink,
                    text.c_str());
    };
    const double span = l.hi - l.lo;
    for (size_t i = 0; i < l.ticks.values.size(); ++i)
    {
        const double t = span > 0.0 ? (l.ticks.values[i] - l.lo) / span : 0.5;
        const float ty = bar_max.y - float(t) * bar_h;
        dl->AddLine(ImVec2(bar_min.x - 4.0f * m.scale, ty), ImVec2(bar_min.x, ty), ink);
        label_left(ty, l.ticks.labels[i]);
    }
    if (l.nan)
    {
        const ImVec2 nan_min(bar_min.x, bar_max.y + m.line * 0.4f);
        const ImVec2 nan_max(bar_max.x, nan_min.y + m.line * 0.8f);
        const Rgb n = map.nan_color;
        dl->AddRectFilled(nan_min, nan_max, ImGui::ColorConvertFloat4ToU32(ImVec4(n[0], n[1], n[2], 1.0f)));
        label_left(nan_min.y + m.line * 0.4f, "NaN");
    }
}

} // namespace

LegendTicks legend_ticks(double lo, double hi, int max_ticks)
{
    LegendTicks t;
    if (!std::isfinite(lo) || !std::isfinite(hi))
    {
        return t;
    }
    if (hi < lo)
    {
        std::swap(lo, hi);
    }
    const double big = std::max(std::abs(lo), std::abs(hi));
    if (hi - lo <= big * 1e-12 || big == 0.0)
    {
        t.values = {lo};
        t.labels = {std::format("{:.4g}", lo)};
        return t;
    }
    // step: the smallest 1, 2 or 5 times a power of ten with at most max_ticks ticks inside
    max_ticks = std::max(max_ticks, 2);
    auto count = [&](double s) {
        return std::floor(hi / s + 1e-9) - std::ceil(lo / s - 1e-9) + 1.0;
    };
    double mag = std::pow(10.0, std::floor(std::log10((hi - lo) / double(max_ticks))));
    double step = mag;
    for (int i = 0; i < 12; ++i, mag *= 10.0)
    {
        bool found = false;
        for (double f : {1.0, 2.0, 5.0})
        {
            if (count(f * mag) <= double(max_ticks))
            {
                step = f * mag;
                found = true;
                break;
            }
        }
        if (found)
        {
            break;
        }
    }
    const double eps = step * 1e-6;
    for (double v = std::ceil((lo - eps) / step) * step; v <= hi + eps; v += step)
    {
        t.values.push_back(std::abs(v) < eps ? 0.0 : v);
    }

    // a shared power of ten for very small / large values: labels like 0, 2.5, 5 and "×10⁻⁴"
    const int power = int(std::floor(std::log10(big)));
    const int shared = (power >= 4 || power <= -3) ? power : 0;
    if (shared != 0)
    {
        t.exponent = "×10" + superscript(shared);
    }
    const double unit = std::pow(10.0, double(shared));
    const int decimals = std::clamp(int(-std::floor(std::log10(step / unit) + 1e-9)), 0, 6);
    for (double v : t.values)
    {
        t.labels.push_back(std::format("{:.{}f}", v / unit, decimals));
    }
    return t;
}

float color_legends_width(const Scene& scene, const View& view, float view_height)
{
    const Metrics m = metrics();
    const float bar_h = bar_height(scene, view, view_height, false, m);
    std::vector<Legend> legends = build_legends(scene, view, bar_h, m);
    if (legends.empty())
    {
        return 0.0f;
    }
    const float left = place(legends, 0.0f, m.margin, view_height - m.margin, false, false, false, m);
    return -left + 2.0f * m.margin;
}

void draw_color_legends(const Scene& scene, const View& view, ImVec2 min, ImVec2 max, bool overlay,
                        bool light_background)
{
    const Metrics m = metrics();
    const float bar_h = bar_height(scene, view, max.y - min.y, overlay, m);
    std::vector<Legend> legends = build_legends(scene, view, bar_h, m);
    const LegendPlacement p = view.settings.legend;
    const bool align_top = overlay && (p == LegendPlacement::OverlayTopRight || p == LegendPlacement::OverlayTopLeft);
    const bool align_left =
        overlay && (p == LegendPlacement::OverlayTopLeft || p == LegendPlacement::OverlayBottomLeft);
    // bottom overlays stay above the status line at the bottom of the interactive view
    const float bottom = overlay && !align_top ? max.y - m.margin - m.line * 1.6f : max.y - m.margin;
    const float anchor_x = align_left ? min.x + m.margin : max.x - m.margin;
    place(legends, anchor_x, min.y + m.margin, bottom, overlay, align_top, align_left, m);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    for (const Legend& l : legends)
    {
        // a box a bit wider than the area (a narrow tile) is drawn anyway: better than none
        if (l.pos.x + 0.5f * l.size.x >= min.x && l.pos.y >= min.y - 1.0f)
        {
            draw_legend(dl, l, bar_h, overlay, light_background && !overlay, m);
        }
    }
}

} // namespace mesh_tools::viewer

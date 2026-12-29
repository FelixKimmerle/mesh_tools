#include "headset_tools.hpp"

#include "render/mesh_geometry.hpp"
#include "scene/scene.hpp"
#include "ui/theme.hpp"

#include <imgui.h>
#include <imgui_internal.h> // HoveredId

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <utility>

namespace mesh_tools::viewer
{

using Eigen::Isometry3d;
using Eigen::Vector3d;
using headset::Placement;
using headset::RoomPanel;

namespace
{

constexpr uint32_t menu_pixels = 1320;
constexpr float menu_scale = 1.9f; // 38 px text: 1.7 cm on the panel, 25 mm seen from 1 m
constexpr uint32_t sheet_pixels = 2048;
constexpr float label_font = 44.0f, card_font = 40.0f; // px
constexpr double card_meters_per_pixel = 0.011 / 40.0;
constexpr float gap = 6.0f; // px between texts on the sheet
constexpr size_t most_lines = 2048;

ImU32 color_of(proc::EntityKind kind, float alpha)
{
    ImVec4 c = kind == proc::EntityKind::Node   ? alert_color()
               : kind == proc::EntityKind::Edge ? value_color()
               : kind == proc::EntityKind::Face ? action_color()
                                                : ImVec4(1.0f, 0.68f, 0.28f, 1.0f);
    c.w = alpha;
    return ImGui::ColorConvertFloat4ToU32(c);
}

// The rectangle `size` (scene units) around `at`, facing `z`.
Eigen::Matrix4d rectangle(const Vector3d& at, const Vector3d& x, const Vector3d& y, const Vector3d& z,
                          const Eigen::Vector2d& size)
{
    Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
    m.col(0).head<3>() = x * size.x();
    m.col(1).head<3>() = y * size.y();
    m.col(2).head<3>() = z * size.y();
    m.col(3).head<3>() = at;
    return m;
}

// Axes of something at `at` in the room that faces the eyes and stands upright, or as upright as the head from
// above and below.
Eigen::Matrix3d facing(const Vector3d& at, const Isometry3d& head)
{
    const Vector3d z = (head.translation() - at).stableNormalized();
    Vector3d x = Vector3d::UnitY().cross(z);
    if (x.norm() < 0.3)
    {
        x = head.linear().col(0) - z * z.dot(head.linear().col(0));
    }
    x.normalize();
    Eigen::Matrix3d axes;
    axes << x, z.cross(x), z;
    return axes;
}

Buffer line_buffer(const VulkanContext& ctx)
{
    return Buffer(ctx, 2 * most_lines * sizeof(WireVertex), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT,
                  VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
}

} // namespace

HeadsetTools::HeadsetTools(const VulkanContext& ctx)
    : panel(1.0), m_menu(ctx, menu_pixels, menu_pixels, menu_scale), m_sheet(ctx, sheet_pixels, sheet_pixels, 1.0f)
{
    for (LineSet& set : m_lines)
    {
        for (Lines& lines : set)
        {
            lines.buffer = line_buffer(ctx);
        }
    }
}

// =============================================================================
// Menu
// =============================================================================

void HeadsetTools::use_panel(double dt, const Isometry3d& head, const std::array<headset::HandState, 2>& hands,
                             const headset::SceneHands& scene)
{
    const bool button = hands[0].menu || hands[1].menu;
    if (button && !m_menu_button)
    {
        if (panel.open())
        {
            panel.close();
        }
        else
        {
            panel.show(head);
            m_shown = true;
        }
    }
    m_menu_button = button;
    panel.update(dt, head, hands, {scene.occupied(0), scene.occupied(1)}, scene.settings);
}

HeadsetMenuActions HeadsetTools::draw_menu(double dt, const HeadsetMenuState& state, std::array<float, 2>& pulse)
{
    if (!panel.open())
    {
        return {};
    }
    const std::optional<RoomPanel::Pointer>& pointer = panel.pointer();
    const auto at =
        pointer
            ? std::optional(ImVec2(float(pointer->at.x()) * m_menu.width(), float(pointer->at.y()) * m_menu.height()))
            : std::nullopt;
    // (one notch of a wheel: 5 lines)
    m_menu.set_mouse(at, pointer && pointer->pressed, pointer ? static_cast<float>(pointer->scroll * dt / 5.0) : 0.0f);
    if (std::exchange(m_shown, false) && state.scene.objects().empty())
    {
        m_page = HeadsetMenuPage::Open; // nothing else is of use
    }
    HeadsetMenuActions actions;
    m_menu.draw(dt, [&] {
        actions = draw_headset_menu(state, m_page);
        if (!at)
        {
            return;
        }
        ImDrawList* const list = ImGui::GetForegroundDrawList();
        list->AddCircleFilled(*at, 9.0f, IM_COL32(255, 255, 255, 235));
        list->AddCircle(*at, 10.0f, IM_COL32(0, 0, 0, 235), 0, 3.0f);
        // felt: a widget under the ray, and pressing it
        const unsigned hovered = ImGui::GetCurrentContext()->HoveredId;
        float& felt = pulse[size_t(pointer->hand)];
        if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && hovered)
        {
            felt = std::max(felt, 0.4f);
        }
        else if (hovered && hovered != m_hovered)
        {
            felt = std::max(felt, 0.08f);
        }
        m_hovered = hovered;
    });
    if (actions.close)
    {
        panel.close();
    }
    return actions;
}

// =============================================================================
// Texts
// =============================================================================

ImVec2 HeadsetTools::reserve(float width, float height, Tag& tag)
{
    const float sheet = m_sheet.width();
    if (m_row_x + width + gap > sheet)
    {
        m_row_x = 0.0f;
        m_row_y += m_row_height + gap;
        m_row_height = 0.0f;
    }
    if (width > sheet || m_row_y + height > m_sheet.height())
    {
        tag = {}; // full
        return ImVec2(-1e4f, -1e4f);
    }
    const ImVec2 at(m_row_x, m_row_y);
    m_row_x = std::ceil(m_row_x + width + gap);
    m_row_height = std::max(m_row_height, height);
    tag.part = {at.x / sheet, at.y / sheet, (at.x + width) / sheet, (at.y + height) / sheet};
    tag.size = {width, height};
    return at;
}

HeadsetTools::Tag HeadsetTools::draw_label(ImDrawList& list, const SpatialLabel& label)
{
    const std::string text = std::to_string(label.id);
    const ImVec2 size = ImGui::GetFont()->CalcTextSizeA(label_font, FLT_MAX, 0.0f, text.c_str());
    const float pad = 0.22f * label_font;
    const float height = size.y + pad, width = std::max(size.x + 2.5f * pad, height);
    Tag tag;
    const ImVec2 min = reserve(width + 4.0f, height + 4.0f, tag);
    const ImVec2 a(min.x + 2.0f, min.y + 2.0f), b(a.x + width, a.y + height);
    const bool node = label.kind == proc::EntityKind::Node;
    const float strong = label.surface ? 1.0f : 0.6f, round = node ? 0.5f * height : 0.12f * height;
    list.AddRectFilled(a, b, node ? color_of(label.kind, label.surface ? 1.0f : 0.8f) : IM_COL32(8, 8, 8, 225), round);
    list.AddRect(a, b, node ? IM_COL32(8, 8, 8, 230) : color_of(label.kind, strong), round, 0,
                 label.surface ? 3.0f : 2.0f);
    list.AddText(ImGui::GetFont(), label_font, ImVec2(a.x + 0.5f * (width - size.x), a.y + 0.5f * (height - size.y)),
                 node ? IM_COL32(8, 8, 8, 255) : color_of(label.kind, label.surface ? 1.0f : 0.8f), text.c_str());
    return tag;
}

HeadsetTools::Tag HeadsetTools::draw_card(ImDrawList& list, const std::vector<ControlHint>& rows)
{
    if (rows.empty())
    {
        return {};
    }
    ImFont* const font = ImGui::GetFont();
    const auto width_of = [&](const std::string& text) {
        return font->CalcTextSizeA(card_font, FLT_MAX, 0.0f, text.c_str()).x;
    };
    float first = 0.0f, second = 0.0f;
    for (const ControlHint& row : rows)
    {
        first = std::max(first, width_of(row.button));
        second = std::max(second, width_of(row.action));
    }
    const float pad = 0.5f * card_font, line = 1.25f * card_font;
    Tag tag;
    const ImVec2 min = reserve(first + second + 3.2f * pad, line * float(rows.size()) + 1.4f * pad, tag);
    const ImVec2 max(min.x + float(tag.size.x()), min.y + float(tag.size.y()));
    list.AddRectFilled(min, max, IM_COL32(10, 12, 14, 215), 0.3f * card_font);
    float y = min.y + 0.7f * pad + 0.5f * (line - card_font);
    for (const ControlHint& row : rows)
    {
        list.AddText(font, card_font, ImVec2(min.x + pad, y), ImGui::ColorConvertFloat4ToU32(action_color()),
                     row.button.c_str());
        list.AddText(font, card_font, ImVec2(min.x + first + 2.2f * pad, y), IM_COL32(235, 238, 240, 255),
                     row.action.c_str());
        y += line;
    }
    return tag;
}

HeadsetTools::Tag HeadsetTools::draw_caption(ImDrawList& list, const std::string& text)
{
    return text.empty() ? Tag{} : draw_card(list, {{text, ""}});
}

void HeadsetTools::fill_lines()
{
    m_line_set = (m_line_set + 1) % m_lines.size();
    LineSet& set = m_lines[m_line_set];
    std::array<std::vector<WireVertex>, std::tuple_size_v<LineSet>> vertices;
    for (const SpatialLine& line : m_texts.labels.lines)
    {
        std::vector<WireVertex>& out = vertices[(line.over ? 2 : 0) + (line.surface ? 1 : 0)];
        if (out.size() < 2 * most_lines)
        {
            add_line(out, line.a.cast<float>(), line.b.cast<float>());
        }
    }
    for (size_t i = 0; i < set.size(); ++i)
    {
        set[i].count = static_cast<uint32_t>(vertices[i].size());
        if (set[i].count > 0)
        {
            set[i].buffer.write(vertices[i].data(), vertices[i].size() * sizeof(WireVertex));
        }
    }
}

void HeadsetTools::draw_texts(double dt, Texts texts)
{
    m_texts = std::move(texts);
    fill_lines();
    m_row_x = m_row_y = m_row_height = 0.0f;
    m_label_tags.clear();
    m_sheet.draw(dt, [this] {
        ImDrawList& list = *ImGui::GetBackgroundDrawList();
        for (size_t i = 0; i < 2; ++i)
        {
            m_card_tags[i] = draw_card(list, m_texts.cards[i]);
            m_caption_tags[i] = draw_caption(list, m_texts.captions[i]);
        }
        for (const SpatialLabel& label : m_texts.labels.labels)
        {
            m_label_tags.push_back(draw_label(list, label));
        }
    });
}

void HeadsetTools::record(VkCommandBuffer cb)
{
    m_menu.record(cb);
    m_sheet.record(cb);
}

void HeadsetTools::add(const Placement& place, const Isometry3d& head, const std::array<headset::HandState, 2>& hands,
                       bool labels, RoomItems& room, std::vector<MarkItem>& marks) const
{
    // Everything is given in the scene: axes of the room there.
    const auto put = [&](const Canvas& canvas, const Tag& tag, const Vector3d& at, const Eigen::Matrix3d& axes,
                         double units_per_pixel) {
        if (tag.size.x() <= 0.0)
        {
            return;
        }
        const Eigen::Matrix3d turned = place.rotation.conjugate().toRotationMatrix() * axes;
        room.pictures.push_back({canvas.texture(), tag.part,
                                 rectangle(place.to_scene(at), turned.col(0), turned.col(1), turned.col(2),
                                           tag.size * (units_per_pixel / place.scale))});
    };
    if (labels)
    {
        const LineSet& set = m_lines[m_line_set];
        const auto draw = [](std::vector<MarkItem>& out, const Lines& lines, const std::array<float, 4>& color,
                             float width) {
            if (lines.count > 0)
            {
                MarkItem m;
                m.vertices = &lines.buffer;
                m.count = lines.count;
                m.edges = m.smooth = true;
                m.color = color;
                m.size = width;
                out.push_back(m);
            }
        };
        const auto light = [](float opacity) { return std::array<float, 4>{0.95f, 0.95f, 0.95f, opacity}; };
        draw(marks, set[0], light(0.35f), 2.5f);
        draw(marks, set[1], light(0.9f), 2.5f);
        // The copies lie over the mesh, whatever its color: light lines with a dark border.
        for (const size_t i : {size_t(2), size_t(3)})
        {
            const bool surface = i == 3;
            draw(room.overlays, set[i], {0.03f, 0.03f, 0.03f, surface ? 0.7f : 0.4f}, 6.0f);
            draw(room.overlays, set[i], light(surface ? 0.95f : 0.4f), 2.5f);
        }
        // (the far ones first)
        std::vector<std::pair<double, size_t>> order;
        for (size_t i = 0; i < m_label_tags.size(); ++i)
        {
            const Vector3d at = place.to_room(m_texts.labels.labels[i].at);
            order.push_back({-(at - head.translation()).norm(), i});
        }
        std::sort(order.begin(), order.end());
        for (const auto& [distance, i] : order)
        {
            const SpatialLabel& label = m_texts.labels.labels[i];
            const Vector3d at = place.to_room(label.at);
            put(m_sheet, m_label_tags[i], at, facing(at, head), label.height * place.scale / label_font);
        }
    }
    for (size_t i = 0; i < 2; ++i)
    {
        if (!hands[i].tracked)
        {
            continue;
        }
        const Vector3d hand = hands[i].grip.translation();
        const Eigen::Matrix3d axes = facing(hand, head);
        const double outwards = i == 0 ? -1.0 : 1.0;
        const Vector3d beside =
            hand + axes.col(0) * outwards * (0.055 + 0.5 * m_card_tags[i].size.x() * card_meters_per_pixel);
        put(m_sheet, m_card_tags[i], beside, facing(beside, head), card_meters_per_pixel);
        const Vector3d above = headset::SceneHands::palm(hands[i]) + axes.col(1) * 0.085;
        put(m_sheet, m_caption_tags[i], above, facing(above, head), 1.3 * card_meters_per_pixel);
    }
    if (panel.open())
    {
        const Tag all{{0.0f, 0.0f, 1.0f, 1.0f}, {m_menu.width(), m_menu.height()}};
        put(m_menu, all, panel.pose().translation(), panel.pose().linear(), RoomPanel::width / double(m_menu.width()));
    }
}

std::optional<std::pair<RoomItems, std::array<Vector3d, 4>>> HeadsetTools::menu_alone(const RoomItems& room) const
{
    if (!panel.open() || room.pictures.empty())
    {
        return std::nullopt;
    }
    RoomItems alone = room;
    alone.tunnel = {};
    alone.overlays.clear();
    alone.pictures = {room.pictures.back()};
    const Eigen::Vector2d half = 0.5 * panel.size();
    const auto corner = [&](double x, double y) -> Vector3d {
        return panel.pose() * Vector3d(x * half.x(), y * half.y(), 0.0);
    };
    return std::pair{std::move(alone), std::array{corner(-1, 1), corner(1, 1), corner(1, -1), corner(-1, -1)}};
}

} // namespace mesh_tools::viewer

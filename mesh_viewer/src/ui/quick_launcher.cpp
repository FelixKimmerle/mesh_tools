#include "quick_launcher.hpp"

#include "core/generators/surface_generators.hpp"
#include "pipeline/filter.hpp"
#include "theme.hpp"
#include "widgets.hpp"

#include <Eigen/Dense>
#include <imgui.h>

#include <algorithm>
#include <cctype>
#include <format>
#include <string_view>
#include <vector>

namespace mesh_tools::viewer
{

namespace
{

struct GenEntry
{
    const char* name;
    const char* description;
    const char* keywords;
    int kind_index; // cast to QuickLauncher::GenKind
};

constexpr GenEntry kGenerators[] = {
    {"Icosphere", "Subdivided icosahedron sphere (20 * 4^level tris)", "sphere ico mesh", 0},
    {"Octasphere", "Subdivided octahedron sphere (8 * 4^level tris)", "sphere octa bem", 1},
    {"Cubesphere", "Projected cube sphere (quads or mixed)", "sphere cube quad", 2},
    {"UV Sphere", "Latitude / longitude sphere (triangles)", "sphere uv lat lon", 3},
    {"Box", "Axis-aligned box surface (quads or triangles)", "cube block box", 4},
    {"Torus", "Genus-1 torus around the z axis", "ring donut torus", 5},
    {"Circle", "Counter-clockwise 2D circle curve (line cells)", "curve loop coil circle", 6},
    {"Annulus", "2D ring bounded by outer and inner circles", "curve washer annulus", 7},
    {"Rectangle", "2D axis-aligned rectangle curve (line cells)", "curve quad rectangle", 8},
};

bool icontains(std::string_view haystack, std::string_view needle)
{
    if (needle.empty())
    {
        return true;
    }
    auto eq = [](char a, char b) {
        return std::tolower(static_cast<unsigned char>(a)) == std::tolower(static_cast<unsigned char>(b));
    };
    return std::search(haystack.begin(), haystack.end(), needle.begin(), needle.end(), eq) != haystack.end();
}

// Match every space-separated token against name, description, or keywords.
bool matches_query(std::string_view query, std::string_view name, std::string_view desc, std::string_view extra = {})
{
    size_t pos = 0;
    while (pos < query.size())
    {
        while (pos < query.size() && std::isspace(static_cast<unsigned char>(query[pos])))
        {
            ++pos;
        }
        size_t end = pos;
        while (end < query.size() && !std::isspace(static_cast<unsigned char>(query[end])))
        {
            ++end;
        }
        if (end > pos)
        {
            const std::string_view tok = query.substr(pos, end - pos);
            if (!icontains(name, tok) && !icontains(desc, tok) && !icontains(extra, tok))
            {
                return false;
            }
        }
        pos = end;
    }
    return true;
}

} // namespace

void QuickLauncher::open()
{
    m_open = true;
    m_focus_input = true;
    m_query[0] = '\0';
    m_selected = 0;
}

void QuickLauncher::draw_generator_params(GenKind kind)
{
    auto& p = m_params;
    ImGui::PushItemWidth(110.0f);
    switch (kind)
    {
    case GenKind::Icosphere:
    case GenKind::Octasphere:
        ImGui::DragFloat("Radius", &p.radius, 0.02f, 1e-4f, 1e4f, "%.3g");
        ImGui::SameLine(0.0f, 16.0f);
        ImGui::SliderInt("Level", &p.level, 0, 6);
        break;
    case GenKind::Cubesphere:
        ImGui::DragFloat("Radius", &p.radius, 0.02f, 1e-4f, 1e4f, "%.3g");
        ImGui::SameLine(0.0f, 16.0f);
        ImGui::SliderInt("Subdivs", &p.cube_n, 1, 64);
        ImGui::SameLine(0.0f, 16.0f);
        widgets::checkbox("Mixed", &p.cube_mixed);
        break;
    case GenKind::UvSphere:
        ImGui::DragFloat("Radius", &p.radius, 0.02f, 1e-4f, 1e4f, "%.3g");
        ImGui::SameLine(0.0f, 12.0f);
        ImGui::SliderInt("Lon", &p.uv_lon, 4, 128);
        ImGui::SameLine(0.0f, 12.0f);
        ImGui::SliderInt("Lat", &p.uv_lat, 3, 64);
        break;
    case GenKind::Box:
        ImGui::SetNextItemWidth(180.0f);
        ImGui::DragFloat3("Size", p.box_size, 0.02f, 1e-4f, 1e4f, "%.3g");
        ImGui::SameLine(0.0f, 12.0f);
        ImGui::SetNextItemWidth(130.0f);
        ImGui::InputInt3("Divs", p.box_n);
        ImGui::SameLine(0.0f, 12.0f);
        widgets::checkbox("Tris", &p.box_tris);
        break;
    case GenKind::Torus:
        ImGui::SetNextItemWidth(85.0f);
        ImGui::DragFloat("Major R", &p.torus_R, 0.02f, 1e-4f, 1e4f, "%.3g");
        ImGui::SameLine(0.0f, 12.0f);
        ImGui::SetNextItemWidth(85.0f);
        ImGui::DragFloat("Minor r", &p.torus_r, 0.01f, 1e-4f, 1e4f, "%.3g");
        ImGui::SameLine(0.0f, 12.0f);
        ImGui::SetNextItemWidth(80.0f);
        ImGui::SliderInt("nu", &p.torus_nu, 6, 128);
        ImGui::SameLine(0.0f, 12.0f);
        ImGui::SetNextItemWidth(80.0f);
        ImGui::SliderInt("nv", &p.torus_nv, 4, 64);
        ImGui::SameLine(0.0f, 12.0f);
        widgets::checkbox("Tris", &p.torus_tris);
        break;
    case GenKind::Circle:
        ImGui::DragFloat("Radius", &p.radius, 0.02f, 1e-4f, 1e4f, "%.3g");
        ImGui::SameLine(0.0f, 16.0f);
        ImGui::SliderInt("Segments", &p.circle_n, 4, 512);
        break;
    case GenKind::Annulus:
        ImGui::SetNextItemWidth(85.0f);
        ImGui::DragFloat("Outer R", &p.ann_outer, 0.02f, 1e-4f, 1e4f, "%.3g");
        ImGui::SameLine(0.0f, 12.0f);
        ImGui::SetNextItemWidth(85.0f);
        ImGui::DragFloat("Inner r", &p.ann_inner, 0.02f, 1e-4f, 1e4f, "%.3g");
        ImGui::SameLine(0.0f, 12.0f);
        ImGui::SetNextItemWidth(80.0f);
        ImGui::SliderInt("n_out", &p.ann_n_outer, 4, 256);
        ImGui::SameLine(0.0f, 12.0f);
        ImGui::SetNextItemWidth(80.0f);
        ImGui::SliderInt("n_in", &p.ann_n_inner, 4, 256);
        break;
    case GenKind::Rectangle:
        ImGui::SetNextItemWidth(150.0f);
        ImGui::DragFloat2("Size", p.rect_size, 0.02f, 1e-4f, 1e4f, "%.3g");
        ImGui::SameLine(0.0f, 16.0f);
        ImGui::SetNextItemWidth(110.0f);
        ImGui::InputInt2("Divs", p.rect_n);
        break;
    }
    ImGui::SetNextItemWidth(200.0f);
    ImGui::DragFloat3("Center", p.center, 0.05f, -1e4f, 1e4f, "%.3g");
    ImGui::PopItemWidth();
}

std::pair<std::string, proc::Mesh64> QuickLauncher::build_generator(GenKind kind) const
{
    const auto& p = m_params;
    const Eigen::Vector3d c(p.center[0], p.center[1], p.center[2]);
    const double r = std::max<double>(p.radius, 1e-6);
    switch (kind)
    {
    case GenKind::Icosphere:
        return {std::format("Icosphere (L{})", p.level), proc::gen::icosphere(r, std::clamp(p.level, 0, 6), c)};
    case GenKind::Octasphere:
        return {std::format("Octasphere (L{})", p.level), proc::gen::octasphere(r, std::clamp(p.level, 0, 6), c)};
    case GenKind::Cubesphere:
        return {std::format("Cubesphere ({})", p.cube_n),
                proc::gen::cubesphere(r, std::clamp(p.cube_n, 1, 64), p.cube_mixed, c)};
    case GenKind::UvSphere:
        return {"UV Sphere", proc::gen::uv_sphere(std::clamp(p.uv_lon, 4, 256), std::clamp(p.uv_lat, 3, 128), r, c)};
    case GenKind::Box: {
        const Eigen::Vector3d half(std::max<double>(p.box_size[0], 1e-6) * 0.5,
                                   std::max<double>(p.box_size[1], 1e-6) * 0.5,
                                   std::max<double>(p.box_size[2], 1e-6) * 0.5);
        return {"Box", proc::gen::box(c - half, c + half, std::max(p.box_n[0], 1), std::max(p.box_n[1], 1),
                                      std::max(p.box_n[2], 1), p.box_tris)};
    }
    case GenKind::Torus: {
        const double R = std::max<double>(p.torus_R, 1e-5);
        const double rr = std::clamp<double>(p.torus_r, 1e-6, R * 0.99);
        return {"Torus", proc::gen::torus(R, rr, std::max(p.torus_nu, 4), std::max(p.torus_nv, 3), p.torus_tris, c)};
    }
    case GenKind::Circle:
        return {std::format("Circle ({})", p.circle_n), proc::gen::circle(r, std::max(p.circle_n, 3), c)};
    case GenKind::Annulus: {
        const double ro = std::max<double>(p.ann_outer, 1e-5);
        const double ri = std::clamp<double>(p.ann_inner, 1e-6, ro * 0.99);
        return {"Annulus", proc::gen::annulus(ro, ri, std::max(p.ann_n_outer, 3), std::max(p.ann_n_inner, 3), c)};
    }
    case GenKind::Rectangle: {
        const Eigen::Vector3d half(std::max<double>(p.rect_size[0], 1e-6) * 0.5,
                                   std::max<double>(p.rect_size[1], 1e-6) * 0.5, 0.0);
        return {"Rectangle",
                proc::gen::rectangle(c - half, c + half, std::max(p.rect_n[0], 1), std::max(p.rect_n[1], 1))};
    }
    }
    return {"Icosphere", proc::gen::icosphere(1.0, 3)};
}

LauncherResult QuickLauncher::draw(ObjectId target_mesh, const std::string& target_name)
{
    LauncherResult result;
    if (!m_open)
    {
        return result;
    }

    struct Item
    {
        bool is_generator = true;
        int index = 0; // GenEntry index or filter_types() index
        const char* name = nullptr;
        const char* description = nullptr;
        bool enabled = true;
    };
    std::vector<Item> items;
    for (const auto& g : kGenerators)
    {
        if (matches_query(m_query, g.name, g.description, std::string("gen generate ") + g.keywords))
        {
            items.push_back({true, g.kind_index, g.name, g.description, true});
        }
    }
    const auto& filters = filter_types();
    for (size_t i = 0; i < filters.size(); ++i)
    {
        const auto& ft = filters[i];
        if (matches_query(m_query, ft.name, ft.description, "flt filter"))
        {
            items.push_back({false, int(i), ft.name, ft.description, target_mesh != 0});
        }
    }

    if (items.empty())
    {
        m_selected = 0;
    }
    else
    {
        m_selected = std::clamp(m_selected, 0, int(items.size()) - 1);
    }

    const ImGuiViewport* vp = ImGui::GetMainViewport();
    const float init_w = std::min(1080.0f, vp->WorkSize.x - 40.0f);
    const float init_h = std::min(640.0f, vp->WorkSize.y - 60.0f);
    ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x + 0.5f * (vp->WorkSize.x - init_w), vp->WorkPos.y + 40.0f),
                            ImGuiCond_Appearing);
    ImGui::SetNextWindowSize(ImVec2(init_w, init_h), ImGuiCond_Appearing);
    ImGui::SetNextWindowSizeConstraints(ImVec2(500.0f, 260.0f),
                                        ImVec2(vp->WorkSize.x - 24.0f, vp->WorkSize.y - 48.0f));

    // Toned-down Glasscockpit accents: subtle slate-cyan border and muted semantic tags.
    const ImVec4 border_col(0.28f, 0.50f, 0.58f, 0.90f);
    const ImVec4 gen_tag_col(0.48f, 0.78f, 0.56f, 1.0f);
    const ImVec4 flt_tag_col(0.44f, 0.74f, 0.84f, 1.0f);

    ImGui::PushStyleColor(ImGuiCol_Border, border_col);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 1.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(10.0f, 8.0f));
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoCollapse |
                                   ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoDocking |
                                   ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse;

    bool execute = false;
    if (ImGui::Begin("##QuickLauncher", nullptr, flags))
    {
        // Close on Escape, or on a left click genuinely outside the window (padded by 14 px so
        // grabbing the resize borders/corners never triggers a close).
        const ImVec2 win_pos = ImGui::GetWindowPos();
        const ImVec2 win_sz = ImGui::GetWindowSize();
        const ImVec2 mp = ImGui::GetIO().MousePos;
        constexpr float pad = 14.0f;
        const bool outside_padded = mp.x < win_pos.x - pad || mp.x > win_pos.x + win_sz.x + pad ||
                                    mp.y < win_pos.y - pad || mp.y > win_pos.y + win_sz.y + pad;
        if (ImGui::IsKeyPressed(ImGuiKey_Escape, false) ||
            (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && outside_padded && !ImGui::IsAnyItemActive() &&
             !ImGui::IsWindowHovered(ImGuiHoveredFlags_RootAndChildWindows |
                                     ImGuiHoveredFlags_AllowWhenBlockedByActiveItem)))
        {
            m_open = false;
        }

        // Header + search input
        ImGui::TextUnformatted("QUICK LAUNCH");
        ImGui::SameLine();
        ImGui::TextDisabled("Generators & Filters  |  Enter: run  |  Tab: parameters  |  Esc: close");

        if (m_focus_input)
        {
            ImGui::SetKeyboardFocusHere();
            m_focus_input = false;
        }
        ImGui::SetNextItemWidth(-1.0f);
        const bool enter_in_input =
            ImGui::InputTextWithHint("##search", "Type to filter (e.g. torus, octasphere, curl, normal)...", m_query,
                                     sizeof(m_query), ImGuiInputTextFlags_EnterReturnsTrue);
        if (enter_in_input && !items.empty())
        {
            execute = true;
        }

        // Arrow navigation works even while search box has focus
        if (!items.empty())
        {
            if (ImGui::IsKeyPressed(ImGuiKey_DownArrow, true))
            {
                m_selected = (m_selected + 1) % int(items.size());
            }
            if (ImGui::IsKeyPressed(ImGuiKey_UpArrow, true))
            {
                m_selected = (m_selected - 1 + int(items.size())) % int(items.size());
            }
            if (!enter_in_input && ImGui::IsKeyPressed(ImGuiKey_Enter, false) && !ImGui::IsAnyItemActive())
            {
                execute = true;
            }
        }

        ImGui::Separator();

        // Reserve exact HiDPI-aware space at the bottom for the parameter / action bar so the
        // outer window never scrolls and Create / Apply are always visible.
        const float row_h = ImGui::GetFrameHeightWithSpacing();
        const float text_h = ImGui::GetTextLineHeightWithSpacing();
        const float sep_h = ImGui::GetStyle().ItemSpacing.y * 2.0f + 2.0f;
        const float footer_h = (!items.empty() && items[m_selected].is_generator)
                                   ? (sep_h + text_h + 3.0f * row_h + 4.0f)
                                   : (sep_h + row_h + 4.0f);
        const float list_h = std::max(80.0f, ImGui::GetContentRegionAvail().y - footer_h);
        if (ImGui::BeginChild("##launcher_list", ImVec2(0.0f, list_h), false))
        {
            if (items.empty())
            {
                ImGui::TextDisabled("No matching generator or filter.");
            }
            for (int i = 0; i < int(items.size()); ++i)
            {
                const Item& it = items[i];
                const bool sel = (i == m_selected);
                ImGui::PushID(i);
                ImGui::BeginDisabled(!it.enabled);
                if (ImGui::Selectable("##row", sel, ImGuiSelectableFlags_AllowDoubleClick, ImVec2(0.0f, 20.0f)))
                {
                    m_selected = i;
                    if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
                    {
                        execute = true;
                    }
                }
                if (ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
                {
                    ImGui::SetTooltip("%s: %s", it.name, it.description);
                }
                if (sel &&
                    (ImGui::IsKeyPressed(ImGuiKey_DownArrow, true) || ImGui::IsKeyPressed(ImGuiKey_UpArrow, true)))
                {
                    ImGui::SetScrollHereY(0.5f);
                }
                ImGui::SameLine(4.0f);
                ImGui::TextColored(it.is_generator ? gen_tag_col : flt_tag_col, it.is_generator ? "[GEN]" : "[FLT]");
                ImGui::SameLine(60.0f);
                ImGui::TextUnformatted(it.name);
                ImGui::SameLine(208.0f);
                ImGui::TextDisabled("%s", it.description);
                ImGui::EndDisabled();
                ImGui::PopID();
            }
        }
        ImGui::EndChild();

        // Bottom parameter / target bar for the highlighted item
        if (!items.empty())
        {
            const Item& cur = items[m_selected];
            ImGui::Separator();
            const ImGuiStyle& style = ImGui::GetStyle();
            if (cur.is_generator)
            {
                ImGui::TextDisabled("Parameters (optional; press Enter to create with current values):");
                draw_generator_params(static_cast<GenKind>(cur.index));
                if (ImGui::SmallButton("Reset defaults"))
                {
                    m_params = GeneratorParams{};
                }
                const char* create_label = "Create [Enter]";
                const float btn_w = ImGui::CalcTextSize(create_label).x + style.FramePadding.x * 2.0f + 12.0f;
                ImGui::SameLine();
                const float right_x = ImGui::GetContentRegionMax().x - btn_w;
                if (right_x > ImGui::GetCursorPosX() + 8.0f)
                {
                    ImGui::SetCursorPosX(right_x);
                }
                ImGui::PushStyleColor(ImGuiCol_Button, toggle_on_color());
                if (ImGui::Button(create_label, ImVec2(btn_w, 0.0f)))
                {
                    execute = true;
                }
                ImGui::PopStyleColor();
            }
            else
            {
                if (target_mesh != 0)
                {
                    ImGui::TextDisabled("Target mesh:");
                    ImGui::SameLine();
                    ImGui::TextColored(gen_tag_col, "%s", target_name.c_str());
                    const char* apply_label = "Apply [Enter]";
                    const float btn_w = ImGui::CalcTextSize(apply_label).x + style.FramePadding.x * 2.0f + 12.0f;
                    ImGui::SameLine();
                    const float right_x = ImGui::GetContentRegionMax().x - btn_w;
                    if (right_x > ImGui::GetCursorPosX() + 8.0f)
                    {
                        ImGui::SetCursorPosX(right_x);
                    }
                    ImGui::PushStyleColor(ImGuiCol_Button, toggle_on_color());
                    if (ImGui::Button(apply_label, ImVec2(btn_w, 0.0f)))
                    {
                        execute = true;
                    }
                    ImGui::PopStyleColor();
                }
                else
                {
                    ImGui::TextColored(alert_color(), "Add or load a mesh first to apply filters.");
                }
            }

            if (execute && cur.enabled)
            {
                if (cur.is_generator)
                {
                    result.generated_mesh = build_generator(static_cast<GenKind>(cur.index));
                }
                else if (target_mesh != 0)
                {
                    result.filter_type = cur.name;
                    result.filter_input = target_mesh;
                }
                m_open = false;
            }
        }
    }
    ImGui::End();
    ImGui::PopStyleVar(2);
    ImGui::PopStyleColor();
    return result;
}

} // namespace mesh_tools::viewer

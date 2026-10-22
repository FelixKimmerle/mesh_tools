#include "properties_panel.hpp"

#include "coloring_ui.hpp"
#include "core/cell_geometry.hpp"
#include "panel_names.hpp"
#include "widgets.hpp"

#include <imgui.h>
#include <implot.h>

#include <algorithm>
#include <complex>
#include <format>
#include <map>
#include <string>

namespace mesh_tools::viewer
{

namespace
{

using widgets::format_count;
using widgets::property_row;

std::string range_text(const ValueRange& r)
{
    std::string text = r.valid() ? std::format("[{:.6g}, {:.6g}]", r.min, r.max) : std::string("-");
    if (r.non_finite > 0)
        text += std::format("  +{} NaN/inf", r.non_finite);
    return text;
}

// Data arrays with their ranges ("Data Arrays" of ParaView's Information panel).
// Multi-component arrays show the magnitude range and expand to the components.
void field_table(const char* id, const std::vector<FieldInfo>& fields)
{
    if (fields.empty())
    {
        ImGui::TextDisabled("none");
        return;
    }
    const ImGuiTableFlags flags = ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_RowBg |
                                  ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_NoSavedSettings;
    if (!ImGui::BeginTable(id, 3, flags))
        return;
    ImGui::TableSetupColumn("Name", ImGuiTableColumnFlags_WidthStretch, 0.32f);
    ImGui::TableSetupColumn("Type", ImGuiTableColumnFlags_WidthStretch, 0.2f);
    ImGui::TableSetupColumn("Range", ImGuiTableColumnFlags_WidthStretch, 0.48f);
    ImGui::TableHeadersRow();
    for (const auto& f : fields)
    {
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        bool open = false;
        if (f.components > 1)
            open = ImGui::TreeNodeEx(f.name.c_str(), ImGuiTreeNodeFlags_SpanAvailWidth);
        else
            widgets::wrapped_text(f.name);
        ImGui::TableSetColumnIndex(1);
        if (f.components > 1)
            ImGui::Text("%s [%zu]", f.type.c_str(), f.components);
        else
            ImGui::TextUnformatted(f.type.c_str());
        ImGui::TableSetColumnIndex(2);
        widgets::wrapped_text(range_text(f.ranges.magnitude));
        if (f.components > 1)
            widgets::item_tooltip(f.complex ? "Range of the magnitude (of |z|)" : "Range of the magnitude");
        if (!open)
            continue;
        for (size_t c = 0; c < f.ranges.components.size(); ++c)
        {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            ImGui::Indent();
            ImGui::TextDisabled("%s", component_label(int(c), f.components).c_str());
            ImGui::Unindent();
            ImGui::TableSetColumnIndex(2);
            widgets::wrapped_text(range_text(f.ranges.components[c]));
        }
        ImGui::TreePop();
    }
    ImGui::EndTable();
}

void bounds_table(const proc::Aabb& box)
{
    if (!box.valid())
    {
        ImGui::TextDisabled("empty");
        return;
    }
    const ImGuiTableFlags flags = ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_RowBg |
                                  ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_NoSavedSettings;
    if (!ImGui::BeginTable("##bounds", 4, flags))
        return;
    ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, ImGui::CalcTextSize("W").x * 1.5f);
    ImGui::TableSetupColumn("Min");
    ImGui::TableSetupColumn("Max");
    ImGui::TableSetupColumn("Size");
    ImGui::TableHeadersRow();
    const char* axes[] = {"X", "Y", "Z"};
    for (int a = 0; a < 3; ++a)
    {
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::TextDisabled("%s", axes[a]);
        ImGui::TableSetColumnIndex(1);
        ImGui::Text("%.4g", box.min[a]);
        ImGui::TableSetColumnIndex(2);
        ImGui::Text("%.4g", box.max[a]);
        ImGui::TableSetColumnIndex(3);
        ImGui::Text("%.4g", box.max[a] - box.min[a]);
    }
    ImGui::EndTable();
}

void block_table(const SceneObject& obj)
{
    const ImGuiTableFlags flags = ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_RowBg |
                                  ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_NoSavedSettings;
    if (!ImGui::BeginTable("##blocks", 3, flags))
        return;
    ImGui::TableSetupColumn("Block", ImGuiTableColumnFlags_WidthStretch, 0.45f);
    ImGui::TableSetupColumn("Type", ImGuiTableColumnFlags_WidthStretch, 0.3f);
    ImGui::TableSetupColumn("Cells", ImGuiTableColumnFlags_WidthStretch, 0.25f);
    ImGui::TableHeadersRow();
    for (const auto& b : obj.info.blocks)
    {
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        widgets::wrapped_text(b.name);
        ImGui::TableSetColumnIndex(1);
        if (b.supported)
            widgets::wrapped_text(b.element_type);
        else
            ImGui::TextDisabled("%s (n/a)", b.element_type.c_str());
        ImGui::TableSetColumnIndex(2);
        ImGui::TextUnformatted(format_count(b.num_cells).c_str());
    }
    ImGui::EndTable();
}

// Field data is not tied to points or cells (any tuple count), so it is plotted
// instead of colored: x = tuple index, one line per component (or transposed).
// Arrays with the same shape can be overlaid, e.g. initial / final / ground truth.
void field_data_plot(const SceneObject& obj)
{
    if (!obj.mesh)
        return;
    struct Array
    {
        std::string name;
        size_t components = 0, tuples = 0;
        std::vector<double> values; // tuple-major, like the file
    };
    std::vector<Array> arrays;
    for (const auto& [name, field] : obj.mesh->field_data)
    {
        Array a{name, std::max<size_t>(field.num_components, 1)};
        std::visit(
            [&](const auto& values) {
                a.values.reserve(values.size());
                for (const auto& v : values)
                {
                    using T = std::decay_t<decltype(v)>;
                    if constexpr (std::is_same_v<T, std::complex<double>>)
                        a.values.push_back(std::abs(v));
                    else
                        a.values.push_back(static_cast<double>(v));
                }
            },
            field.data);
        a.tuples = a.values.size() / a.components;
        if (a.tuples > 0)
            arrays.push_back(std::move(a));
    }
    if (arrays.empty())
        return;
    std::ranges::sort(arrays, {}, &Array::name);

    // UI state, shared by all objects (the panel shows one at a time).
    static std::string selected;
    static bool transpose = false; // x = component index, one line per tuple
    static bool overlay = true;    // also draw arrays of the same shape
    static int line = -1;          // -1: all lines, else one line (component / tuple)

    auto it = std::ranges::find(arrays, selected, &Array::name);
    if (it == arrays.end())
        it = arrays.begin();
    if (ImGui::BeginCombo("Array", it->name.c_str()))
    {
        for (auto a = arrays.begin(); a != arrays.end(); ++a)
            if (ImGui::Selectable(std::format("{} ({} x {})", a->name, a->tuples, a->components).c_str(), a == it))
                it = a;
        ImGui::EndCombo();
    }
    selected = it->name;
    ImGui::Checkbox("Transpose", &transpose);
    ImGui::SameLine();
    ImGui::Checkbox("Overlay same shape", &overlay);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Also plot the other arrays with %zu x %zu values", it->tuples, it->components);

    const size_t points = transpose ? it->components : it->tuples; // along x
    const size_t lines = transpose ? it->tuples : it->components;
    line = std::clamp(line, -1, static_cast<int>(lines) - 1);
    ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x * 0.5f);
    ImGui::SliderInt(transpose ? "Tuple (-1 = all)" : "Component (-1 = all)", &line, -1, static_cast<int>(lines) - 1);

    if (!ImPlot::BeginPlot("##field_plot", ImVec2(-1, ImGui::GetContentRegionAvail().x * 0.75f)))
        return;
    ImPlot::SetupAxes(transpose ? "component" : "tuple", "value", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
    ImPlot::SetupLegend(ImPlotLocation_NorthEast, ImPlotLegendFlags_Outside);
    std::vector<double> ys(points);
    for (const Array& a : arrays)
    {
        if (&a != &*it && !(overlay && a.tuples == it->tuples && a.components == it->components))
            continue;
        for (size_t l = 0; l < lines; ++l)
        {
            if (line >= 0 && l != static_cast<size_t>(line))
                continue;
            for (size_t x = 0; x < points; ++x)
                ys[x] = transpose ? a.values[l * a.components + x] : a.values[x * a.components + l];
            const std::string label = lines > 1 ? std::format("{} [{}]", a.name, l) : a.name;
            ImPlot::PlotLine(label.c_str(), ys.data(), static_cast<int>(points));
        }
    }
    ImPlot::EndPlot();
}

void draw_object(SceneObject& obj)
{
    if (ImGui::CollapsingHeader("Coloring", ImGuiTreeNodeFlags_DefaultOpen))
        draw_coloring_section(obj);
    if (ImGui::CollapsingHeader("General", ImGuiTreeNodeFlags_DefaultOpen) &&
        widgets::begin_property_table("##general"))
    {
        property_row("Name", obj.name);
        property_row("Source", obj.source.empty() ? "generated" : obj.source.string());
        property_row("Points", format_count(obj.info.num_points));
        property_row("Cells", format_count(obj.info.num_cells));
        property_row("Cell blocks", std::to_string(obj.info.blocks.size()));
        if (obj.boundary)
            property_row("Surface",
                         std::format("{} triangles, {} edges", format_count(obj.boundary.gpu->triangle_count()),
                                     format_count(obj.boundary.gpu->edge_count())));
        if (obj.cells)
            property_row("Exploded",
                         std::format("{} triangles, {} edges", format_count(obj.cells.gpu->triangle_count()),
                                     format_count(obj.cells.gpu->edge_count())));
        widgets::end_property_table();
    }
    if (ImGui::CollapsingHeader("Bounds", ImGuiTreeNodeFlags_DefaultOpen))
        bounds_table(obj.info.bounds);
    if (ImGui::CollapsingHeader("Cell blocks", ImGuiTreeNodeFlags_DefaultOpen))
        block_table(obj);
    if (ImGui::CollapsingHeader("Point data", ImGuiTreeNodeFlags_DefaultOpen))
        field_table("##point_data", obj.info.point_fields);
    if (ImGui::CollapsingHeader("Cell data", ImGuiTreeNodeFlags_DefaultOpen))
        field_table("##cell_data", obj.info.cell_fields);
    if (ImGui::CollapsingHeader("Field data"))
    {
        field_table("##field_data", obj.info.field_data);
        field_data_plot(obj);
    }
}

void draw_block(const SceneObject& obj, size_t index)
{
    const auto& b = obj.info.blocks[index];
    if (ImGui::CollapsingHeader("Cell block", ImGuiTreeNodeFlags_DefaultOpen) &&
        widgets::begin_property_table("##block"))
    {
        property_row("Mesh", obj.name);
        property_row("Name", b.name);
        property_row("Element type", b.element_type);
        property_row("Cells", format_count(b.num_cells));
        property_row("Displayed", b.supported ? (obj.block_visible[index] ? "yes" : "hidden") : "no (unsupported)");
        if (obj.boundary && index < obj.boundary.gpu->blocks().size())
        {
            const auto& r = obj.boundary.gpu->blocks()[index];
            property_row("Surface", std::format("{} triangles, {} edges", format_count(r.index_count / 3),
                                                format_count(r.edge_vertex_count / 2)));
        }
        widgets::end_property_table();
    }
    if (ImGui::CollapsingHeader("Cell data", ImGuiTreeNodeFlags_DefaultOpen))
        field_table("##block_cell_data", b.cell_fields);
}

// Value(s) of tuple `index` of a field, e.g. "1.5" or "(0, 1, 2.5)".
std::string field_value(const Field& field, uint64_t index)
{
    return std::visit(
        [&](const auto& values) -> std::string {
            const size_t n = field.num_components;
            if (n == 0 || (index + 1) * n > values.size())
                return "-";
            auto one = [](const auto& v) -> std::string {
                using T = std::decay_t<decltype(v)>;
                if constexpr (std::is_same_v<T, std::complex<double>>)
                    return std::format("{:.6g}{:+.6g}i", v.real(), v.imag());
                else if constexpr (std::is_floating_point_v<T>)
                    return std::format("{:.6g}", v);
                else
                    return std::format("{}", static_cast<int64_t>(v));
            };
            if (n == 1)
                return one(values[index]);
            std::string out = "(";
            for (size_t c = 0; c < n; ++c)
                out += (c ? ", " : "") + one(values[index * n + c]);
            return out + ")";
        },
        field.data);
}

void draw_cell(const SceneObject& obj, uint32_t block_index, uint64_t cell)
{
    const auto& mesh = *obj.mesh;
    const auto& block = mesh.cell_blocks[block_index];
    if (cell >= proc::num_cells(block))
        return;
    const auto nodes = proc::cell_nodes(block, cell);

    if (ImGui::CollapsingHeader("Cell", ImGuiTreeNodeFlags_DefaultOpen) && widgets::begin_property_table("##cell"))
    {
        property_row("Mesh", obj.name);
        property_row("Cell block", block.name);
        property_row("Element type", obj.info.blocks[block_index].element_type);
        property_row("Cell index", std::format("{} (of {})", cell, format_count(proc::num_cells(block))));
        const Eigen::Vector3d c = proc::cell_center(mesh, {block_index, cell});
        property_row("Center", std::format("({:.4g}, {:.4g}, {:.4g})", c.x(), c.y(), c.z()));
        widgets::end_property_table();
    }

    if (ImGui::CollapsingHeader("Nodes", ImGuiTreeNodeFlags_DefaultOpen))
    {
        const ImGuiTableFlags flags = ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_RowBg |
                                      ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_NoSavedSettings;
        if (ImGui::BeginTable("##nodes", 4, flags))
        {
            ImGui::TableSetupColumn("Id");
            ImGui::TableSetupColumn("X");
            ImGui::TableSetupColumn("Y");
            ImGui::TableSetupColumn("Z");
            ImGui::TableHeadersRow();
            for (int64_t n : nodes)
            {
                const Eigen::Vector3d p = proc::point(mesh, n);
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::Text("%lld", static_cast<long long>(n));
                for (int a = 0; a < 3; ++a)
                {
                    ImGui::TableSetColumnIndex(a + 1);
                    ImGui::Text("%.4g", p[a]);
                }
            }
            ImGui::EndTable();
        }
    }

    if (ImGui::CollapsingHeader("Cell data", ImGuiTreeNodeFlags_DefaultOpen))
    {
        if (block.cell_data.empty())
            ImGui::TextDisabled("none");
        else if (widgets::begin_property_table("##cell_values"))
        {
            std::map<std::string, const Field*> sorted;
            for (const auto& [name, field] : block.cell_data)
                sorted[name] = &field;
            for (const auto& [name, field] : sorted)
                property_row(name, field_value(*field, cell));
            widgets::end_property_table();
        }
    }
}

void draw_selection_list(const Scene& scene, const Selection& selection)
{
    const ImGuiTableFlags flags = ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_RowBg |
                                  ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_NoSavedSettings |
                                  ImGuiTableFlags_ScrollY;
    const float rows = float(std::min<size_t>(selection.items.size(), 8) + 1);
    if (!ImGui::BeginTable("##selection", 3, flags, ImVec2(0.0f, rows * ImGui::GetFrameHeightWithSpacing())))
        return;
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn("Mesh", ImGuiTableColumnFlags_WidthStretch, 0.4f);
    ImGui::TableSetupColumn("Block", ImGuiTableColumnFlags_WidthStretch, 0.4f);
    ImGui::TableSetupColumn("Cell", ImGuiTableColumnFlags_WidthStretch, 0.2f);
    ImGui::TableHeadersRow();
    for (const auto& item : selection.items)
    {
        const SceneObject* obj = scene.find(item.object);
        if (!obj)
            continue;
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::TextUnformatted(obj->name.c_str());
        ImGui::TableSetColumnIndex(1);
        if (item.kind != SelectionItem::Kind::Object && item.block < obj->info.blocks.size())
            ImGui::TextUnformatted(obj->info.blocks[item.block].name.c_str());
        else
            ImGui::TextDisabled("all");
        ImGui::TableSetColumnIndex(2);
        if (item.kind == SelectionItem::Kind::Cell)
            ImGui::Text("%llu", static_cast<unsigned long long>(item.cell));
        else
            ImGui::TextDisabled("all");
    }
    ImGui::EndTable();
}

} // namespace

void draw_properties_panel(Scene& scene, const Selection& selection)
{
    ImGui::Begin(panel_names::properties);
    const SelectionItem* item = selection.primary();
    SceneObject* obj = item ? scene.find(item->object) : nullptr;
    if (!obj)
        widgets::wrapped_text("Select a mesh in the Scene panel or click into the 3D view.");
    else
    {
        if (selection.items.size() > 1)
        {
            if (ImGui::CollapsingHeader(std::format("Selection ({} items)###selection", selection.items.size()).c_str(),
                                        ImGuiTreeNodeFlags_DefaultOpen))
                draw_selection_list(scene, selection);
            ImGui::TextDisabled("Details of the last selected item:");
        }
        if (item->kind == SelectionItem::Kind::Object || item->block >= obj->info.blocks.size())
            draw_object(*obj);
        else if (item->kind == SelectionItem::Kind::Block)
            draw_block(*obj, item->block);
        else
            draw_cell(*obj, item->block, item->cell);
    }
    ImGui::End();
}

} // namespace mesh_tools::viewer

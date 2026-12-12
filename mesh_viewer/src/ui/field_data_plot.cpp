#include "field_data_plot.hpp"

#include "widgets.hpp"

#include <imgui.h>
#include <implot.h>

#include <algorithm>
#include <format>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

void draw_field_data_plot(const SceneObject& obj)
{
    if (!obj.mesh)
    {
        return;
    }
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
        a.tuples = num_tuples(field);
        a.values.resize(a.tuples * a.components);
        for (size_t t = 0; t < a.tuples; ++t)
        {
            for (size_t c = 0; c < a.components; ++c)
            {
                a.values[t * a.components + c] = field_value(field, t, int(c)); // complex: |z|
            }
        }
        if (a.tuples > 0)
        {
            arrays.push_back(std::move(a));
        }
    }
    if (arrays.empty())
    {
        return;
    }
    std::ranges::sort(arrays, {}, &Array::name);

    // UI state, shared by all objects (the panel shows one at a time).
    static std::string selected;
    static bool transpose = false; // x = component index, one line per tuple
    static bool overlay = true;    // also draw arrays of the same shape
    static int line = -1;          // -1: all lines, else one line (component / tuple)

    auto it = std::ranges::find(arrays, selected, &Array::name);
    if (it == arrays.end())
    {
        it = arrays.begin();
    }
    if (ImGui::BeginCombo("Array", it->name.c_str()))
    {
        for (auto a = arrays.begin(); a != arrays.end(); ++a)
        {
            if (ImGui::Selectable(std::format("{} ({} x {})", a->name, a->tuples, a->components).c_str(), a == it))
            {
                it = a;
            }
        }
        ImGui::EndCombo();
    }
    selected = it->name;
    widgets::checkbox("Transpose", &transpose);
    ImGui::SameLine();
    widgets::checkbox("Overlay same shape", &overlay);
    if (ImGui::IsItemHovered())
    {
        ImGui::SetTooltip("Also plot the other arrays with %zu x %zu values", it->tuples, it->components);
    }

    const size_t points = transpose ? it->components : it->tuples; // along x
    const size_t lines = transpose ? it->tuples : it->components;
    line = std::clamp(line, -1, static_cast<int>(lines) - 1);
    ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x * 0.5f);
    ImGui::SliderInt(transpose ? "Tuple (-1 = all)" : "Component (-1 = all)", &line, -1, static_cast<int>(lines) - 1);

    if (!ImPlot::BeginPlot("##field_plot", ImVec2(-1, ImGui::GetContentRegionAvail().x * 0.75f)))
    {
        return;
    }
    ImPlot::SetupAxes(transpose ? "component" : "tuple", "value", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
    ImPlot::SetupLegend(ImPlotLocation_NorthEast, ImPlotLegendFlags_Outside);
    std::vector<double> ys(points);
    for (const Array& a : arrays)
    {
        if (&a != &*it && !(overlay && a.tuples == it->tuples && a.components == it->components))
        {
            continue;
        }
        for (size_t l = 0; l < lines; ++l)
        {
            if (line >= 0 && l != static_cast<size_t>(line))
            {
                continue;
            }
            for (size_t x = 0; x < points; ++x)
            {
                ys[x] = transpose ? a.values[l * a.components + x] : a.values[x * a.components + l];
            }
            const std::string label = lines > 1 ? std::format("{} [{}]", a.name, l) : a.name;
            ImPlot::PlotLine(label.c_str(), ys.data(), static_cast<int>(points));
        }
    }
    ImPlot::EndPlot();
}

} // namespace mesh_tools::viewer

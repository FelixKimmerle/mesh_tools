#include "filters.hpp"

#include "core/filters/gradient.hpp"
#include "filter_ui.hpp"
#include "scene/coloring.hpp"
#include "ui/widgets.hpp"

#include <imgui.h>

#include <algorithm>
#include <format>

namespace mesh_tools::viewer
{

namespace
{

using filter_ui::field_combo;
using filter_ui::find_info;

// =============================================================================
// Gradient: point scalar -> 3D vector (point or cell data), same mesh.
// =============================================================================
class GradientFilter : public Filter
{
  public:
    std::string field;
    int component = 0; // or magnitude_component
    proc::FieldLocation output = proc::FieldLocation::Point;
    std::string output_name; // empty: grad(<field>)

    const char* type_name() const override
    {
        return "Gradient";
    }
    std::vector<Port> input_ports() const override
    {
        return {{"input", DataKind::Mesh}};
    }
    std::vector<Port> output_ports() const override
    {
        return {{"mesh", DataKind::Mesh}};
    }

    void init_parameters(std::span<const InputData> inputs) override
    {
        if (inputs.empty() || !inputs[0].info)
        {
            return;
        }
        const auto& fields = inputs[0].info->point_fields;
        if (find_info(fields, field))
        {
            return;
        }
        field = fields.empty() ? std::string() : fields.front().name; // scalars first, if any
        for (const auto& f : fields)
        {
            if (f.components == 1 && !f.complex)
            {
                field = f.name;
                break;
            }
        }
        component = 0;
    }

    bool draw_parameters(std::span<const InputData> inputs) override
    {
        if (inputs.empty() || !inputs[0].info)
        {
            return false;
        }
        bool changed = false;
        const auto& fields = inputs[0].info->point_fields;
        if (field_combo("Array", fields, field, [](const FieldInfo&) { return true; }))
        {
            component = 0;
            changed = true;
        }
        widgets::item_tooltip("Point data array to differentiate");
        if (const FieldInfo* f = find_info(fields, field); f && f->components > 1)
        {
            if (ImGui::BeginCombo("Component", component_label(component, f->components).c_str()))
            {
                for (int c = magnitude_component; c < static_cast<int>(f->components); ++c)
                {
                    if (ImGui::Selectable(component_label(c, f->components).c_str(), c == component))
                    {
                        changed |= c != component;
                        component = c;
                    }
                }
                ImGui::EndCombo();
            }
        }
        int location = output == proc::FieldLocation::Point ? 0 : 1;
        if (ImGui::Combo("Store as", &location, "Point data\0Cell data\0"))
        {
            output = location == 0 ? proc::FieldLocation::Point : proc::FieldLocation::Cell;
            changed = true;
        }
        widgets::item_tooltip("Cell data: the exact gradient per cell (constant on linear simplices).\n"
                              "Point data: average of the cells around each node (smooth).");
        char buffer[128];
        std::snprintf(buffer, sizeof(buffer), "%s", output_name.c_str());
        ImGui::InputTextWithHint("Result name", ("grad(" + field + ")").c_str(), buffer, sizeof(buffer));
        if (ImGui::IsItemDeactivatedAfterEdit())
        {
            output_name = buffer;
            changed = true;
        }
        return changed;
    }

    std::string check(std::span<const InputData> inputs) const override
    {
        if (inputs.empty() || !inputs[0].mesh)
        {
            return "No input mesh.";
        }
        if (field.empty())
        {
            return "The input has no point data to differentiate.";
        }
        if (!inputs[0].mesh->point_data.contains(field))
        {
            return "Point data array '" + field + "' not found in the input.";
        }
        return {};
    }

    Job make_job(std::span<const InputData> inputs) const override
    {
        const InputData in = inputs[0];
        proc::GradientOptions options{field, component, output, output_name};
        return [in, options](JobProgress& progress) {
            progress.set("Copying mesh", 0.0f);
            proc::Mesh64 mesh = *in.mesh; // the input stays untouched
            proc::add_gradient(mesh, options,
                               [&](std::string_view stage, float f) { progress.set(stage, 0.05f + 0.85f * f); });
            progress.set("Data ranges", 0.9f);
            OutputData out;
            out.kind = DataKind::Mesh;
            out.mesh = prepare_same_topology({}, std::move(mesh), in.origin, *in.boundary, in.cells);
            out.origin = in.origin;
            out.model = in.model;
            out.hides_input = true;
            return std::vector<OutputData>{std::move(out)};
        };
    }
};

} // namespace

std::unique_ptr<Filter> make_gradient_filter()
{
    return std::make_unique<GradientFilter>();
}

} // namespace mesh_tools::viewer

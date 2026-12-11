#include "filters.hpp"

#include "core/filters/vector_calculus.hpp"
#include "filter_ui.hpp"
#include "ui/widgets.hpp"

#include <imgui.h>

#include <cmath>
#include <cstdio>
#include <numbers>

namespace mesh_tools::viewer
{

namespace
{

using filter_ui::field_combo;
using filter_ui::find_info;

// Shared base for Curl and Divergence (both differentiate a point vector field).
class VectorDerivFilter : public Filter
{
  public:
    std::string field;
    double phase = 0.0;
    proc::FieldLocation output = proc::FieldLocation::Point;
    std::string output_name;

    explicit VectorDerivFilter(bool is_curl) : m_is_curl(is_curl) {}

    const char* type_name() const override
    {
        return m_is_curl ? "Curl" : "Divergence";
    }
    std::vector<Port> input_ports() const override
    {
        return {{"input", DataKind::Mesh}};
    }
    std::vector<Port> output_ports() const override
    {
        return {{"mesh", DataKind::Mesh}};
    }

    int min_components() const
    {
        return m_is_curl ? 3 : 2;
    }

    void init_parameters(std::span<const InputData> inputs) override
    {
        if (inputs.empty() || !inputs[0].info)
        {
            return;
        }
        const auto& fields = inputs[0].info->point_fields;
        auto ok = [&](const FieldInfo& f) {
            return static_cast<int>(f.components) >= min_components() && f.components <= 3;
        };
        if (const FieldInfo* cur = find_info(fields, field); cur && ok(*cur))
        {
            return;
        }
        field.clear();
        for (const auto& f : fields)
        {
            if (ok(f))
            {
                field = f.name;
                break;
            }
        }
    }

    bool draw_parameters(std::span<const InputData> inputs) override
    {
        if (inputs.empty() || !inputs[0].info)
        {
            return false;
        }
        bool changed = false;
        const auto& fields = inputs[0].info->point_fields;
        auto ok = [&](const FieldInfo& f) {
            return static_cast<int>(f.components) >= min_components() && f.components <= 3;
        };
        if (field_combo("Vector", fields, field, ok))
        {
            changed = true;
        }
        if (const FieldInfo* f = find_info(fields, field); f && f->complex)
        {
            float deg = float(phase * 180.0 / std::numbers::pi);
            if (ImGui::SliderFloat("Phase (deg)", &deg, 0.0f, 360.0f, "%.0f deg"))
            {
                phase = double(deg) * std::numbers::pi / 180.0;
                changed = true;
            }
        }
        int loc = output == proc::FieldLocation::Point ? 0 : 1;
        if (ImGui::Combo("Store as", &loc, "Point data\0Cell data\0"))
        {
            output = loc == 0 ? proc::FieldLocation::Point : proc::FieldLocation::Cell;
            changed = true;
        }
        char buf[128];
        std::snprintf(buf, sizeof(buf), "%s", output_name.c_str());
        const std::string hint = (m_is_curl ? "curl(" : "div(") + field + ")";
        ImGui::InputTextWithHint("Result name", hint.c_str(), buf, sizeof(buf));
        if (ImGui::IsItemDeactivatedAfterEdit())
        {
            output_name = buf;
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
            return m_is_curl ? "The input has no 3-component point vector array."
                             : "The input has no 2/3-component point vector array.";
        }
        const auto it = inputs[0].mesh->point_data.find(field);
        if (it == inputs[0].mesh->point_data.end())
        {
            return "Point data array '" + field + "' not found.";
        }
        if (static_cast<int>(it->second.num_components) < min_components() || it->second.num_components > 3)
        {
            return "'" + field + "' does not have the required number of vector components.";
        }
        return {};
    }

    Job make_job(std::span<const InputData> inputs) const override
    {
        const InputData in = inputs[0];
        const bool is_curl = m_is_curl;
        proc::VectorCalculusOptions opts{field, phase, output, output_name};
        return [in, is_curl, opts](JobProgress& progress) {
            progress.set("Copying mesh", 0.0f);
            proc::Mesh64 mesh = *in.mesh;
            auto cb = [&](std::string_view stage, float f) { progress.set(stage, 0.05f + 0.85f * f); };
            if (is_curl)
            {
                proc::add_curl(mesh, opts, cb);
            }
            else
            {
                proc::add_divergence(mesh, opts, cb);
            }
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

  private:
    bool m_is_curl = true;
};

class MagnitudeFilter : public Filter
{
  public:
    std::string field;
    proc::FieldLocation location = proc::FieldLocation::Point;
    std::string output_name;

    const char* type_name() const override
    {
        return "Magnitude";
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
        const auto& pf = inputs[0].info->point_fields;
        const auto& cf = inputs[0].info->cell_fields;
        if (location == proc::FieldLocation::Point && find_info(pf, field))
        {
            return;
        }
        if (location == proc::FieldLocation::Cell && find_info(cf, field))
        {
            return;
        }
        for (const auto& f : pf)
        {
            if (f.components > 1 || f.complex)
            {
                location = proc::FieldLocation::Point;
                field = f.name;
                return;
            }
        }
        for (const auto& f : cf)
        {
            if (f.components > 1 || f.complex)
            {
                location = proc::FieldLocation::Cell;
                field = f.name;
                return;
            }
        }
        if (!pf.empty())
        {
            location = proc::FieldLocation::Point;
            field = pf.front().name;
        }
        else if (!cf.empty())
        {
            location = proc::FieldLocation::Cell;
            field = cf.front().name;
        }
    }

    bool draw_parameters(std::span<const InputData> inputs) override
    {
        if (inputs.empty() || !inputs[0].info)
        {
            return false;
        }
        bool changed = false;
        int loc = location == proc::FieldLocation::Point ? 0 : 1;
        if (ImGui::Combo("Location", &loc, "Point data\0Cell data\0"))
        {
            location = loc == 0 ? proc::FieldLocation::Point : proc::FieldLocation::Cell;
            const auto& arr = location == proc::FieldLocation::Point ? inputs[0].info->point_fields
                                                                     : inputs[0].info->cell_fields;
            field = arr.empty() ? std::string() : arr.front().name;
            changed = true;
        }
        const auto& fields =
            location == proc::FieldLocation::Point ? inputs[0].info->point_fields : inputs[0].info->cell_fields;
        if (field_combo("Array", fields, field, [](const FieldInfo&) { return true; }))
        {
            changed = true;
        }
        char buf[128];
        std::snprintf(buf, sizeof(buf), "%s", output_name.c_str());
        ImGui::InputTextWithHint("Result name", ("|" + field + "|").c_str(), buf, sizeof(buf));
        if (ImGui::IsItemDeactivatedAfterEdit())
        {
            output_name = buf;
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
            return "The input has no data arrays.";
        }
        return {};
    }

    Job make_job(std::span<const InputData> inputs) const override
    {
        const InputData in = inputs[0];
        proc::MagnitudeOptions opts{field, location, output_name};
        return [in, opts](JobProgress& progress) {
            proc::Mesh64 mesh = *in.mesh;
            proc::add_magnitude(mesh, opts,
                                [&](std::string_view stage, float f) { progress.set(stage, 0.05f + 0.85f * f); });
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

class FieldConvertFilter : public Filter
{
  public:
    std::string field;
    std::string output_name;

    explicit FieldConvertFilter(bool cell_to_point) : m_cell_to_point(cell_to_point) {}

    const char* type_name() const override
    {
        return m_cell_to_point ? "Cell to Point" : "Point to Cell";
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
        const auto& fields = m_cell_to_point ? inputs[0].info->cell_fields : inputs[0].info->point_fields;
        if (find_info(fields, field))
        {
            return;
        }
        field = fields.empty() ? std::string() : fields.front().name;
    }

    bool draw_parameters(std::span<const InputData> inputs) override
    {
        if (inputs.empty() || !inputs[0].info)
        {
            return false;
        }
        bool changed = false;
        const auto& fields = m_cell_to_point ? inputs[0].info->cell_fields : inputs[0].info->point_fields;
        if (field_combo("Array", fields, field, [](const FieldInfo&) { return true; }))
        {
            changed = true;
        }
        char buf[128];
        std::snprintf(buf, sizeof(buf), "%s", output_name.c_str());
        ImGui::InputTextWithHint("Result name", field.c_str(), buf, sizeof(buf));
        if (ImGui::IsItemDeactivatedAfterEdit())
        {
            output_name = buf;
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
            return m_cell_to_point ? "The input has no cell data arrays." : "The input has no point data arrays.";
        }
        return {};
    }

    Job make_job(std::span<const InputData> inputs) const override
    {
        const InputData in = inputs[0];
        const bool c2p = m_cell_to_point;
        proc::FieldConvertOptions opts{field, output_name};
        return [in, c2p, opts](JobProgress& progress) {
            proc::Mesh64 mesh = *in.mesh;
            auto cb = [&](std::string_view stage, float f) { progress.set(stage, 0.05f + 0.85f * f); };
            if (c2p)
            {
                proc::add_cell_to_point(mesh, opts, cb);
            }
            else
            {
                proc::add_point_to_cell(mesh, opts, cb);
            }
            OutputData out;
            out.kind = DataKind::Mesh;
            out.mesh = prepare_same_topology({}, std::move(mesh), in.origin, *in.boundary, in.cells);
            out.origin = in.origin;
            out.model = in.model;
            out.hides_input = true;
            return std::vector<OutputData>{std::move(out)};
        };
    }

  private:
    bool m_cell_to_point = true;
};

} // namespace

std::unique_ptr<Filter> make_curl_filter()
{
    return std::make_unique<VectorDerivFilter>(true);
}
std::unique_ptr<Filter> make_divergence_filter()
{
    return std::make_unique<VectorDerivFilter>(false);
}
std::unique_ptr<Filter> make_magnitude_filter()
{
    return std::make_unique<MagnitudeFilter>();
}
std::unique_ptr<Filter> make_cell_to_point_filter()
{
    return std::make_unique<FieldConvertFilter>(true);
}
std::unique_ptr<Filter> make_point_to_cell_filter()
{
    return std::make_unique<FieldConvertFilter>(false);
}

} // namespace mesh_tools::viewer

#include "filters.hpp"

#include "core/field_values.hpp"
#include "core/filters/vector_calculus.hpp"
#include "core/subset.hpp"
#include "core/surface.hpp"
#include "core/surface/surface_mesh.hpp"
#include "core/triangulation.hpp"
#include "filter_ui.hpp"
#include "ui/widgets.hpp"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

namespace mesh_tools::viewer
{

namespace
{

using filter_ui::field_combo;
using filter_ui::find_info;

class WarpByVectorFilter : public Filter
{
  public:
    std::string field;
    float scale = 1.0f;
    double phase = 0.0;

    const char* type_name() const override
    {
        return "Warp by Vector";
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
        auto ok = [](const FieldInfo& f) { return f.components >= 2 && f.components <= 3; };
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
        auto ok = [](const FieldInfo& f) { return f.components >= 2 && f.components <= 3; };
        if (field_combo("Vector", fields, field, ok))
        {
            changed = true;
        }
        ImGui::DragFloat("Scale", &scale, 0.05f, -1e6f, 1e6f, "%.3g");
        if (ImGui::IsItemDeactivatedAfterEdit())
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
            return "The input has no 2/3-component point vector array.";
        }
        return {};
    }

    Job make_job(std::span<const InputData> inputs) const override
    {
        const InputData in = inputs[0];
        proc::WarpOptions opts{field, double(scale), phase};
        return [in, opts](JobProgress& progress) {
            proc::Mesh64 mesh = *in.mesh;
            proc::warp_by_vector(mesh, opts,
                                 [&](std::string_view stage, float f) { progress.set(stage, 0.1f * f); });
            OutputData out;
            out.kind = DataKind::Mesh;
            out.mesh = prepare_mesh({}, {}, std::move(mesh), &progress);
            out.origin = out.mesh->origin;
            out.model = in.model;
            out.hides_input = true;
            return std::vector<OutputData>{std::move(out)};
        };
    }
};

// Simple parameterless mesh-transform filters (Extract Surface, Triangulate, Refine Uniform, Flip Orientation).
enum class SimpleMeshOp
{
    ExtractSurface,
    Triangulate,
    RefineUniform,
    FlipOrientation,
};

class SimpleMeshFilter : public Filter
{
  public:
    explicit SimpleMeshFilter(SimpleMeshOp op) : m_op(op) {}

    const char* type_name() const override
    {
        switch (m_op)
        {
        case SimpleMeshOp::ExtractSurface:
            return "Extract Surface";
        case SimpleMeshOp::Triangulate:
            return "Triangulate";
        case SimpleMeshOp::RefineUniform:
            return "Refine Uniform";
        case SimpleMeshOp::FlipOrientation:
            return "Flip Orientation";
        }
        return "Mesh";
    }
    std::vector<Port> input_ports() const override
    {
        return {{"input", DataKind::Mesh}};
    }
    std::vector<Port> output_ports() const override
    {
        return {{"mesh", DataKind::Mesh}};
    }
    void init_parameters(std::span<const InputData>) override {}
    bool draw_parameters(std::span<const InputData>) override
    {
        ImGui::TextDisabled("No parameters.");
        return false;
    }
    std::string check(std::span<const InputData> inputs) const override
    {
        if (inputs.empty() || !inputs[0].mesh)
        {
            return "No input mesh.";
        }
        return {};
    }

    Job make_job(std::span<const InputData> inputs) const override
    {
        const InputData in = inputs[0];
        const SimpleMeshOp op = m_op;
        return [in, op](JobProgress& progress) {
            progress.set("Processing mesh", 0.05f);
            proc::Mesh64 mesh;
            switch (op)
            {
            case SimpleMeshOp::ExtractSurface:
                mesh = proc::extract_surface(*in.mesh);
                break;
            case SimpleMeshOp::Triangulate:
                mesh = proc::triangulate(*in.mesh);
                break;
            case SimpleMeshOp::RefineUniform:
                mesh = proc::refine_uniform(*in.mesh);
                break;
            case SimpleMeshOp::FlipOrientation:
                mesh = proc::flip_orientation(*in.mesh);
                break;
            }
            OutputData out;
            out.kind = DataKind::Mesh;
            out.mesh = prepare_mesh({}, {}, std::move(mesh), &progress);
            out.origin = out.mesh->origin;
            out.model = in.model;
            out.hides_input = true;
            return std::vector<OutputData>{std::move(out)};
        };
    }

  private:
    SimpleMeshOp m_op;
};

class ThresholdFilter : public Filter
{
  public:
    std::string field;
    proc::FieldLocation location = proc::FieldLocation::Cell;
    float lo = 0.0f;
    float hi = 1.0f;
    bool initialized_range = false;

    const char* type_name() const override
    {
        return "Threshold";
    }
    std::vector<Port> input_ports() const override
    {
        return {{"input", DataKind::Mesh}};
    }
    std::vector<Port> output_ports() const override
    {
        return {{"mesh", DataKind::Mesh}};
    }

    void reset_range(const FieldInfo* f)
    {
        if (f && f->ranges.magnitude.valid())
        {
            const auto& r = f->components == 1 && !f->complex ? f->ranges.components[0] : f->ranges.magnitude;
            lo = float(r.min);
            hi = float(r.max);
            initialized_range = true;
        }
    }

    void init_parameters(std::span<const InputData> inputs) override
    {
        if (inputs.empty() || !inputs[0].info)
        {
            return;
        }
        const auto& cf = inputs[0].info->cell_fields;
        const auto& pf = inputs[0].info->point_fields;
        if (const FieldInfo* cur = find_info(location == proc::FieldLocation::Cell ? cf : pf, field))
        {
            if (!initialized_range)
            {
                reset_range(cur);
            }
            return;
        }
        if (!cf.empty())
        {
            location = proc::FieldLocation::Cell;
            field = cf.front().name;
            reset_range(&cf.front());
        }
        else if (!pf.empty())
        {
            location = proc::FieldLocation::Point;
            field = pf.front().name;
            reset_range(&pf.front());
        }
    }

    bool draw_parameters(std::span<const InputData> inputs) override
    {
        if (inputs.empty() || !inputs[0].info)
        {
            return false;
        }
        bool changed = false;
        int loc = location == proc::FieldLocation::Cell ? 0 : 1;
        if (ImGui::Combo("Location", &loc, "Cell data\0Point data\0"))
        {
            location = loc == 0 ? proc::FieldLocation::Cell : proc::FieldLocation::Point;
            const auto& arr = location == proc::FieldLocation::Cell ? inputs[0].info->cell_fields
                                                                    : inputs[0].info->point_fields;
            field = arr.empty() ? std::string() : arr.front().name;
            reset_range(arr.empty() ? nullptr : &arr.front());
            changed = true;
        }
        const auto& fields =
            location == proc::FieldLocation::Cell ? inputs[0].info->cell_fields : inputs[0].info->point_fields;
        if (field_combo("Scalar", fields, field, [](const FieldInfo&) { return true; }))
        {
            reset_range(find_info(fields, field));
            changed = true;
        }
        const FieldInfo* f = find_info(fields, field);
        float rmin = lo, rmax = hi;
        if (f && f->ranges.magnitude.valid())
        {
            const auto& r = f->components == 1 && !f->complex ? f->ranges.components[0] : f->ranges.magnitude;
            rmin = float(r.min);
            rmax = float(r.max);
        }
        const float step = std::max((rmax - rmin) * 0.005f, 1e-6f);
        ImGui::DragFloat("Min", &lo, step, rmin, rmax, "%.4g");
        if (ImGui::IsItemDeactivatedAfterEdit())
        {
            changed = true;
        }
        ImGui::DragFloat("Max", &hi, step, rmin, rmax, "%.4g");
        if (ImGui::IsItemDeactivatedAfterEdit())
        {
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
            return "The input has no data arrays to threshold.";
        }
        return {};
    }

    Job make_job(std::span<const InputData> inputs) const override
    {
        const InputData in = inputs[0];
        const std::string fname = field;
        const proc::FieldLocation loc = location;
        const double dlo = std::min(lo, hi), dhi = std::max(lo, hi);
        return [in, fname, loc, dlo, dhi](JobProgress& progress) {
            progress.set("Selecting cells", 0.05f);
            const proc::Mesh64& src = *in.mesh;
            std::vector<proc::CellRef> keep;
            if (loc == proc::FieldLocation::Cell)
            {
                for (size_t b = 0; b < src.cell_blocks.size(); ++b)
                {
                    const auto& block = src.cell_blocks[b];
                    const auto it = block.cell_data.find(fname);
                    if (it == block.cell_data.end())
                    {
                        continue;
                    }
                    const int comp = (it->second.num_components == 1 && !proc::is_complex(it->second))
                                         ? 0
                                         : proc::magnitude_component;
                    for (size_t c = 0; c < proc::num_cells(block); ++c)
                    {
                        const double v = proc::field_value(it->second, c, comp);
                        if (std::isfinite(v) && v >= dlo && v <= dhi)
                        {
                            keep.push_back({uint32_t(b), c});
                        }
                    }
                }
            }
            else
            {
                const auto it = src.point_data.find(fname);
                if (it != src.point_data.end())
                {
                    const int comp = (it->second.num_components == 1 && !proc::is_complex(it->second))
                                         ? 0
                                         : proc::magnitude_component;
                    for (size_t b = 0; b < src.cell_blocks.size(); ++b)
                    {
                        const auto& block = src.cell_blocks[b];
                        for (size_t c = 0; c < proc::num_cells(block); ++c)
                        {
                            const auto nodes = proc::cell_nodes(block, c);
                            if (nodes.empty())
                            {
                                continue;
                            }
                            double s = 0.0;
                            for (int64_t node : nodes)
                            {
                                s += proc::field_value(it->second, size_t(node), comp);
                            }
                            const double v = s / double(nodes.size());
                            if (std::isfinite(v) && v >= dlo && v <= dhi)
                            {
                                keep.push_back({uint32_t(b), c});
                            }
                        }
                    }
                }
            }
            proc::Mesh64 out_mesh = proc::extract_cells(src, keep);
            OutputData out;
            out.kind = DataKind::Mesh;
            out.mesh = prepare_mesh({}, {}, std::move(out_mesh), &progress);
            out.origin = out.mesh->origin;
            out.model = in.model;
            out.hides_input = true;
            return std::vector<OutputData>{std::move(out)};
        };
    }
};

} // namespace

std::unique_ptr<Filter> make_warp_filter()
{
    return std::make_unique<WarpByVectorFilter>();
}
std::unique_ptr<Filter> make_extract_surface_filter()
{
    return std::make_unique<SimpleMeshFilter>(SimpleMeshOp::ExtractSurface);
}
std::unique_ptr<Filter> make_threshold_filter()
{
    return std::make_unique<ThresholdFilter>();
}
std::unique_ptr<Filter> make_triangulate_filter()
{
    return std::make_unique<SimpleMeshFilter>(SimpleMeshOp::Triangulate);
}
std::unique_ptr<Filter> make_refine_filter()
{
    return std::make_unique<SimpleMeshFilter>(SimpleMeshOp::RefineUniform);
}
std::unique_ptr<Filter> make_flip_orientation_filter()
{
    return std::make_unique<SimpleMeshFilter>(SimpleMeshOp::FlipOrientation);
}

} // namespace mesh_tools::viewer

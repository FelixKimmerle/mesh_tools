#include "filters.hpp"

#include "core/filters/glyphs.hpp"
#include "filter_ui.hpp"
#include "scene/coloring.hpp"
#include "ui/widgets.hpp"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <format>
#include <numbers>

namespace mesh_tools::viewer
{

namespace
{

using filter_ui::find_info;
using filter_ui::is_vector;

// =============================================================================
// Glyphs: vector field -> arrows (glyph set), thinned out spatially uniform.
// Size and coloring are display settings of the glyph set (no re-run needed).
// =============================================================================
class GlyphFilter : public Filter
{
  public:
    std::string field;
    double phase = 0.0; // complex arrays: Re(u exp(i phase))
    proc::FieldLocation location = proc::FieldLocation::Point;
    bool surface_only = true;
    proc::GlyphThinning thinning = proc::GlyphThinning::Even;
    int max_glyphs = 20000;
    int stride = 10;

    const char* type_name() const override
    {
        return "Glyphs";
    }
    std::vector<Port> input_ports() const override
    {
        return {{"input", DataKind::Mesh}};
    }
    std::vector<Port> output_ports() const override
    {
        return {{"glyphs", DataKind::Glyphs}};
    }

    void init_parameters(std::span<const InputData> inputs) override
    {
        if (inputs.empty() || !inputs[0].info)
        {
            return;
        }
        const MeshInfo& info = *inputs[0].info;
        const auto& current = location == proc::FieldLocation::Point ? info.point_fields : info.cell_fields;
        if (const FieldInfo* f = find_info(current, field); f && is_vector(*f))
        {
            return;
        }
        field.clear();
        for (const auto& f : info.point_fields)
        {
            if (is_vector(f))
            {
                field = f.name;
                location = proc::FieldLocation::Point;
                return;
            }
        }
        for (const auto& f : info.cell_fields)
        {
            if (is_vector(f))
            {
                field = f.name;
                location = proc::FieldLocation::Cell;
                return;
            }
        }
    }

    bool draw_parameters(std::span<const InputData> inputs) override
    {
        if (inputs.empty() || !inputs[0].info)
        {
            return false;
        }
        const MeshInfo& info = *inputs[0].info;
        bool changed = false;

        const char* suffix = location == proc::FieldLocation::Point ? " (point)" : " (cell)";
        const std::string preview = field.empty() ? std::string("(no vector data)") : field + suffix;
        if (ImGui::BeginCombo("Vectors", preview.c_str()))
        {
            auto entries = [&](const std::vector<FieldInfo>& fields, proc::FieldLocation loc, const char* tag) {
                for (const auto& f : fields)
                {
                    if (!is_vector(f))
                    {
                        continue;
                    }
                    const bool is_selected = f.name == field && loc == location;
                    if (ImGui::Selectable(std::format("{}{}", f.name, tag).c_str(), is_selected) && !is_selected)
                    {
                        field = f.name;
                        location = loc;
                        changed = true;
                    }
                }
            };
            entries(info.point_fields, proc::FieldLocation::Point, " (point)");
            entries(info.cell_fields, proc::FieldLocation::Cell, " (cell)");
            ImGui::EndCombo();
        }
        widgets::item_tooltip("Arrays with 2 or 3 components. No vectors? Create some, e.g. with the\n"
                              "Gradient filter, and feed its output into this filter.");

        // complex vectors: which real vector field (the oscillation at a phase angle)
        const auto& fields = location == proc::FieldLocation::Point ? info.point_fields : info.cell_fields;
        if (const FieldInfo* f = find_info(fields, field); f && f->complex)
        {
            float degrees = float(phase * 180.0 / std::numbers::pi);
            const char* labels[] = {"Real", "Imag", "Phase angle"};
            int part = std::abs(phase) < 1e-9 ? 0 : (std::abs(phase + std::numbers::pi / 2.0) < 1e-9 ? 1 : 2);
            if (ImGui::Combo("Complex", &part, labels, IM_ARRAYSIZE(labels)))
            {
                phase = part == 0 ? 0.0 : (part == 1 ? -std::numbers::pi / 2.0 : phase);
                changed = true;
            }
            widgets::item_tooltip("Arrows of Re(u exp(i phi)): the vectors at the phase angle phi of the\n"
                                  "oscillation (Real: phi = 0, Imag: phi = -90 deg). Abs and phase per\n"
                                  "component are not vectors: color the mesh by them instead.");
            if (part == 2)
            {
                ImGui::SliderFloat("Phase angle", &degrees, -180.0f, 180.0f, "%.0f deg");
                if (ImGui::IsItemDeactivatedAfterEdit())
                {
                    phase = double(degrees) * std::numbers::pi / 180.0;
                    changed = true;
                }
            }
        }

        ImGui::BeginDisabled(location != proc::FieldLocation::Point);
        changed |= ImGui::Checkbox("Surface nodes only", &surface_only);
        ImGui::EndDisabled();
        widgets::item_tooltip("Only glyphs on the outer surface (point data). Inner glyphs are hidden\n"
                              "by the surface anyway unless it is transparent.");

        int mode = static_cast<int>(thinning);
        if (ImGui::Combo("Thinning", &mode, "Even spacing\0Every n-th\0All\0"))
        {
            thinning = static_cast<proc::GlyphThinning>(mode);
            changed = true;
        }
        widgets::item_tooltip("Even spacing: about \"Max glyphs\" glyphs, evenly distributed in space\n"
                              "(one per cube of a uniform grid): dense regions don't clutter.\n"
                              "Every n-th: every n-th node / cell (in storage order).\n"
                              "All: one glyph per node / cell.");
        if (thinning == proc::GlyphThinning::Even)
        {
            ImGui::SliderInt("Max glyphs", &max_glyphs, 100, 1000000, "%d", ImGuiSliderFlags_Logarithmic);
            if (ImGui::IsItemDeactivatedAfterEdit())
            {
                changed = true;
            }
        }
        else if (thinning == proc::GlyphThinning::Stride)
        {
            ImGui::SliderInt("Every n-th", &stride, 1, 1000, "%d", ImGuiSliderFlags_Logarithmic);
            if (ImGui::IsItemDeactivatedAfterEdit())
            {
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
            return "The input has no vector data (2 or 3 components). Tip: Gradient filter first.";
        }
        return {};
    }

    Job make_job(std::span<const InputData> inputs) const override
    {
        const InputData in = inputs[0];
        proc::GlyphOptions options;
        options.field = field;
        options.phase = phase;
        options.location = location;
        options.surface_only = surface_only;
        options.thinning = thinning;
        options.max_glyphs = static_cast<size_t>(std::max(max_glyphs, 1));
        options.stride = static_cast<size_t>(std::max(stride, 1));
        return [in, options](JobProgress& progress) {
            std::vector<uint32_t> surface_nodes;
            float spacing = 0.0f;
            if (in.boundary)
            {
                surface_nodes = in.boundary->surface_vertex_node;
                std::sort(surface_nodes.begin(), surface_nodes.end());
                surface_nodes.erase(std::unique(surface_nodes.begin(), surface_nodes.end()), surface_nodes.end());
                spacing = in.boundary->mean_edge_length();
            }
            OutputData out;
            out.kind = DataKind::Glyphs;
            out.glyphs = std::make_shared<const proc::GlyphSet>(
                proc::sample_glyphs(*in.mesh, in.origin, options, surface_nodes, spacing,
                                    [&](std::string_view stage, float f) { progress.set(stage, f); }));
            out.origin = in.origin;
            out.model = in.model;
            return std::vector<OutputData>{std::move(out)};
        };
    }
};

} // namespace

std::unique_ptr<Filter> make_glyph_filter()
{
    return std::make_unique<GlyphFilter>();
}

std::optional<GlyphParameters> glyph_parameters(const Filter& filter)
{
    const auto* g = dynamic_cast<const GlyphFilter*>(&filter);
    if (!g)
    {
        return std::nullopt;
    }
    return GlyphParameters{g->field, g->phase, g->location, g->surface_only, g->thinning, g->max_glyphs, g->stride};
}

bool set_glyph_parameters(Filter& filter, const GlyphParameters& p)
{
    auto* g = dynamic_cast<GlyphFilter*>(&filter);
    if (!g)
    {
        return false;
    }
    g->field = p.field;
    g->phase = p.phase;
    g->location = p.location;
    g->surface_only = p.surface_only;
    g->thinning = p.thinning;
    g->max_glyphs = p.max_glyphs;
    g->stride = p.stride;
    return true;
}

} // namespace mesh_tools::viewer

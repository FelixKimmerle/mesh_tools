#include "filters.hpp"

#include "core/filters/glyphs.hpp"
#include "ui/widgets.hpp"

#include <imgui.h>

#include <algorithm>

namespace mesh_tools::viewer
{

namespace
{

class NormalGlyphFilter : public Filter
{
  public:
    proc::FieldLocation location = proc::FieldLocation::Cell;
    bool flip = false;
    proc::GlyphThinning thinning = proc::GlyphThinning::Even;
    int max_glyphs = 10000;
    int stride = 10;

    const char* type_name() const override
    {
        return "Normal Glyphs";
    }
    std::vector<Port> input_ports() const override
    {
        return {{"input", DataKind::Mesh}};
    }
    std::vector<Port> output_ports() const override
    {
        return {{"glyphs", DataKind::Glyphs}};
    }

    void init_parameters(std::span<const InputData>) override {}

    bool draw_parameters(std::span<const InputData> inputs) override
    {
        if (inputs.empty() || !inputs[0].info)
        {
            return false;
        }
        bool changed = false;
        int loc = location == proc::FieldLocation::Cell ? 0 : 1;
        if (ImGui::Combo("Location", &loc, "Face centers\0Surface vertices\0"))
        {
            location = loc == 0 ? proc::FieldLocation::Cell : proc::FieldLocation::Point;
            changed = true;
        }
        widgets::item_tooltip("Face centers: exact outward face normal per surface cell.\n"
                              "Surface vertices: area-weighted average normal per vertex.");
        if (ImGui::Checkbox("Flip normals", &flip))
        {
            changed = true;
        }
        int thin = thinning == proc::GlyphThinning::Even ? 0 : (thinning == proc::GlyphThinning::Stride ? 1 : 2);
        if (ImGui::Combo("Thinning", &thin, "Even in space\0Every n-th\0All\0"))
        {
            thinning = thin == 0 ? proc::GlyphThinning::Even
                                 : (thin == 1 ? proc::GlyphThinning::Stride : proc::GlyphThinning::None);
            changed = true;
        }
        if (thinning == proc::GlyphThinning::Even)
        {
            ImGui::InputInt("Max glyphs", &max_glyphs, 500, 5000);
            if (ImGui::IsItemDeactivatedAfterEdit())
            {
                max_glyphs = std::clamp(max_glyphs, 10, 500000);
                changed = true;
            }
        }
        else if (thinning == proc::GlyphThinning::Stride)
        {
            ImGui::InputInt("Stride", &stride, 1, 10);
            if (ImGui::IsItemDeactivatedAfterEdit())
            {
                stride = std::max(stride, 1);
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
        return {};
    }

    Job make_job(std::span<const InputData> inputs) const override
    {
        const InputData in = inputs[0];
        proc::NormalGlyphOptions opts;
        opts.location = location;
        opts.flip = flip;
        opts.thinning = thinning;
        opts.max_glyphs = size_t(std::max(max_glyphs, 1));
        opts.stride = size_t(std::max(stride, 1));
        const float fallback = in.boundary ? in.boundary->mean_edge_length() : 0.1f;
        return [in, opts, fallback](JobProgress& progress) {
            proc::GlyphSet gs = proc::sample_normal_glyphs(
                *in.mesh, in.origin, opts, fallback,
                [&](std::string_view stage, float f) { progress.set(stage, f); });
            OutputData out;
            out.kind = DataKind::Glyphs;
            out.glyphs = std::make_shared<proc::GlyphSet>(std::move(gs));
            out.origin = in.origin;
            out.model = in.model;
            out.hides_input = false;
            return std::vector<OutputData>{std::move(out)};
        };
    }
};

} // namespace

std::unique_ptr<Filter> make_normal_glyph_filter()
{
    return std::make_unique<NormalGlyphFilter>();
}

} // namespace mesh_tools::viewer

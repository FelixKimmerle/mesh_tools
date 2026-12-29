#include "coloring.hpp"

#include "parallel/parallel.hpp"
#include "render/color_map.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <numbers>

namespace mesh_tools::viewer
{

void apply_color_by(ColorBy& color, const proc::Mesh64& mesh, std::optional<FieldAssociation> association,
                    const std::string& field, int component, uint64_t version, bool harmonic)
{
    color.association = association;
    color.block_colors = false;
    color.field = association ? field : std::string();
    color.component = component;
    color.complex_part = ComplexPart::Magnitude;
    color.range = association ? data_range(mesh, color) : ValueRange{};
    color.synced_version = version;
    color.synced_harmonic = harmonic;
}

void apply_complex_part(ColorBy& color, const proc::Mesh64& mesh, ComplexPart part)
{
    const bool was_phase = color.complex_part == ComplexPart::Phase;
    color.complex_part = part;
    if (part == ComplexPart::Phase)
    {
        color.range = {};
        color.range.add(-std::numbers::pi);
        color.range.add(std::numbers::pi);
        if (color.color_map == 0)
        {
            color.color_map = cyclic_color_map();
        }
        return;
    }
    if (was_phase && color.color_map == cyclic_color_map())
    {
        color.color_map = 0;
    }
    color.range = color.active() ? data_range(mesh, color) : ValueRange{};
}

void apply_solid_coloring(ColorBy& color, bool block_colors)
{
    color.association = std::nullopt;
    color.block_colors = block_colors;
    color.field.clear();
    color.component = magnitude_component;
    color.complex_part = ComplexPart::Magnitude;
    color.range = {};
}

std::vector<const Field*> find_fields(const proc::Mesh64& mesh, FieldAssociation association, const std::string& name)
{
    std::vector<const Field*> fields;
    if (association == FieldAssociation::Point)
    {
        if (auto it = mesh.point_data.find(name); it != mesh.point_data.end())
        {
            fields.push_back(&it->second);
        }
        return fields;
    }
    bool any = false;
    for (const auto& block : mesh.cell_blocks)
    {
        const auto it = block.cell_data.find(name);
        fields.push_back(it != block.cell_data.end() ? &it->second : nullptr);
        any = any || it != block.cell_data.end();
    }
    if (!any)
    {
        fields.clear();
    }
    return fields;
}

ValueRange data_range(const proc::Mesh64& mesh, const ColorBy& color)
{
    ValueRange range;
    if (!color.active())
    {
        return range;
    }
    for (const Field* f : find_fields(mesh, *color.association, color.field))
    {
        if (f)
        {
            range.merge(field_range(*f, color.component, color.complex_part));
        }
    }
    return range;
}

namespace
{

// The values at `count` surface vertices, vertex_at(i) each.
template <typename VertexAt>
std::vector<float> scalars_at(const proc::Mesh64& mesh, const MeshGeometry& geometry, const ColorBy& color,
                              size_t count, VertexAt&& vertex_at)
{
    constexpr float nan = std::numeric_limits<float>::quiet_NaN();
    std::vector<float> scalars(count, nan);
    if (!color.active())
    {
        return scalars;
    }
    const auto fields = find_fields(mesh, *color.association, color.field);
    if (fields.empty())
    {
        return scalars;
    }
    if (*color.association == FieldAssociation::Point)
    {
        const Field& f = *fields[0];
        parallel::for_each_index(count, [&](size_t i) {
            scalars[i] =
                float(field_value(f, geometry.surface_vertex_node[vertex_at(i)], color.component, color.complex_part));
        });
        return scalars;
    }
    // Cell data: one value per face (all vertices of a face share it).
    parallel::for_each_index(count, [&](size_t i) {
        const proc::CellRef c = geometry.face_cells[geometry.surface_vertex_face[vertex_at(i)]];
        if (c.block < fields.size() && fields[c.block])
        {
            scalars[i] = float(field_value(*fields[c.block], c.cell, color.component, color.complex_part));
        }
    });
    return scalars;
}

} // namespace

std::vector<float> vertex_scalars(const proc::Mesh64& mesh, const MeshGeometry& geometry, const ColorBy& color)
{
    return scalars_at(mesh, geometry, color, geometry.surface_vertices.size(), [](size_t i) { return i; });
}

std::vector<float> display_scalars(const proc::Mesh64& mesh, const MeshGeometry& geometry, const ColorBy& color)
{
    const std::vector<uint32_t>& source = geometry.display.source;
    return scalars_at(mesh, geometry, color, source.size(), [&](size_t i) { return source[i]; });
}

std::vector<float> mesh_scalars(const proc::Mesh64& mesh, const ColorBy& color)
{
    constexpr float nan = std::numeric_limits<float>::quiet_NaN();
    if (!color.active())
    {
        return {};
    }
    const auto fields = find_fields(mesh, *color.association, color.field);
    if (fields.empty())
    {
        return {};
    }
    if (*color.association == FieldAssociation::Point)
    {
        std::vector<float> values(proc::num_points(mesh), nan);
        parallel::for_each_index(values.size(), [&](size_t n) {
            values[n] = float(field_value(*fields[0], n, color.component, color.complex_part));
        });
        return values;
    }
    size_t cells = 0;
    for (const auto& block : mesh.cell_blocks)
    {
        cells += proc::num_cells(block);
    }
    std::vector<float> values(cells, nan);
    size_t first = 0;
    for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
    {
        const size_t n = proc::num_cells(mesh.cell_blocks[b]);
        if (b < fields.size() && fields[b])
        {
            parallel::for_each_index(n, [&](size_t c) {
                values[first + c] = float(field_value(*fields[b], c, color.component, color.complex_part));
            });
        }
        first += n;
    }
    return values;
}

std::string component_label(int component, size_t num_components)
{
    if (component < 0)
    {
        return "Magnitude";
    }
    if (static_cast<size_t>(component) >= num_components)
    {
        return std::to_string(component);
    }
    if (num_components <= 3)
    {
        return std::string(1, "XYZ"[component]);
    }
    if (num_components == 6) // symmetric tensor, VTK order
    {
        static const char* names[] = {"XX", "YY", "ZZ", "XY", "YZ", "XZ"};
        return names[component];
    }
    if (num_components == 9)
    {
        static const char* names[] = {"XX", "XY", "XZ", "YX", "YY", "YZ", "ZX", "ZY", "ZZ"};
        return names[component];
    }
    return std::to_string(component);
}

std::string color_by_title(const ColorBy& color, size_t num_components, bool complex)
{
    const std::string details = color_by_details(color, num_components, complex);
    return details.empty() ? color.field : std::format("{} ({})", color.field, details);
}

std::string color_by_details(const ColorBy& color, size_t num_components, bool complex)
{
    std::string details;
    if (complex)
    {
        details = to_string(color.complex_part);
    }
    if (num_components > 1)
    {
        details += (details.empty() ? "" : ", ") + component_label(color.component, num_components);
    }
    return details;
}

} // namespace mesh_tools::viewer

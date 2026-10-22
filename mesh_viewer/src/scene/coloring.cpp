#include "coloring.hpp"

#include "parallel/parallel.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>

namespace mesh_tools::viewer
{

std::vector<const Field*> find_fields(const proc::Mesh64& mesh, FieldAssociation association, const std::string& name)
{
    std::vector<const Field*> fields;
    if (association == FieldAssociation::Point)
    {
        if (auto it = mesh.point_data.find(name); it != mesh.point_data.end())
            fields.push_back(&it->second);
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
        fields.clear();
    return fields;
}

ValueRange data_range(const proc::Mesh64& mesh, const ColorBy& color)
{
    ValueRange range;
    if (!color.active())
        return range;
    for (const Field* f : find_fields(mesh, *color.association, color.field))
        if (f)
            range.merge(field_range(*f, color.component, color.complex_part));
    return range;
}

std::vector<float> vertex_scalars(const proc::Mesh64& mesh, const MeshGeometry& geometry, const ColorBy& color)
{
    constexpr float nan = std::numeric_limits<float>::quiet_NaN();
    std::vector<float> scalars(geometry.surface_vertices.size(), nan);
    if (!color.active())
        return scalars;
    const auto fields = find_fields(mesh, *color.association, color.field);
    if (fields.empty())
        return scalars;

    if (*color.association == FieldAssociation::Point)
    {
        const Field& f = *fields[0];
        const size_t n = std::min(scalars.size(), geometry.surface_vertex_node.size());
        parallel::for_each_index(n, [&](size_t v) {
            scalars[v] = float(field_value(f, geometry.surface_vertex_node[v], color.component, color.complex_part));
        });
        return scalars;
    }

    // Cell data: one value per face (all vertices of a face share it).
    std::vector<float> per_face(geometry.face_cells.size(), nan);
    parallel::for_each_index(per_face.size(), [&](size_t i) {
        const proc::CellRef c = geometry.face_cells[i];
        if (c.block < fields.size() && fields[c.block])
            per_face[i] = float(field_value(*fields[c.block], c.cell, color.component, color.complex_part));
    });
    parallel::for_each_index(std::min(scalars.size(), geometry.surface_vertex_face.size()),
                             [&](size_t v) { scalars[v] = per_face[geometry.surface_vertex_face[v]]; });
    return scalars;
}

std::string component_label(int component, size_t num_components)
{
    if (component < 0)
        return "Magnitude";
    if (num_components <= 3)
        return std::string(1, "XYZ"[component]);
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
    std::string details;
    if (complex)
        details = to_string(color.complex_part);
    if (num_components > 1)
        details += (details.empty() ? "" : ", ") + component_label(color.component, num_components);
    return details.empty() ? color.field : std::format("{} ({})", color.field, details);
}

} // namespace mesh_tools::viewer

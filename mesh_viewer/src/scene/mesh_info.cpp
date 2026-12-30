#include "mesh_info.hpp"

#include "core/topology/element_topology.hpp"
#include "core/topology/extraction.hpp"

#include <algorithm>
#include <complex>
#include <type_traits>

namespace mesh_tools::viewer
{

namespace
{

template <typename T> std::string type_name()
{
    if constexpr (std::is_same_v<T, std::complex<double>>)
    {
        return "Complex128";
    }
    else if constexpr (std::is_floating_point_v<T>)
    {
        return "Float" + std::to_string(sizeof(T) * 8);
    }
    else if constexpr (std::is_signed_v<T>)
    {
        return "Int" + std::to_string(sizeof(T) * 8);
    }
    else
    {
        return "UInt" + std::to_string(sizeof(T) * 8);
    }
}

FieldInfo describe_field(const Field& field)
{
    FieldInfo info;
    info.name = field.name;
    info.components = field.num_components;
    std::visit(
        [&](const auto& values) {
            using T = typename std::decay_t<decltype(values)>::value_type;
            info.type = type_name<T>();
            info.tuples = field.num_components ? values.size() / field.num_components : 0;
        },
        field.data);
    info.complex = is_complex(field);
    info.ranges = compute_ranges(field);
    return info;
}

std::vector<FieldInfo> describe_fields(const std::unordered_map<std::string, Field>& fields)
{
    std::vector<FieldInfo> result;
    for (const auto& [name, field] : fields)
    {
        result.push_back(describe_field(field));
    }
    std::sort(result.begin(), result.end(), [](const FieldInfo& a, const FieldInfo& b) { return a.name < b.name; });
    return result;
}

} // namespace

FieldsInfo describe_fields(const proc::Mesh64& mesh)
{
    FieldsInfo out;
    for (const auto& block : mesh.cell_blocks)
    {
        out.blocks.push_back(describe_fields(block.cell_data));
    }
    out.point_fields = describe_fields(mesh.point_data);
    out.field_data = describe_fields(mesh.field_data);
    return out;
}

FieldsInfo describe_fields(const TimeStep& step)
{
    FieldsInfo out;
    for (const auto& cell_data : step.cell_data)
    {
        out.blocks.push_back(describe_fields(cell_data));
    }
    out.point_fields = describe_fields(step.point_data);
    out.field_data = describe_fields(step.field_data);
    return out;
}

void update_mesh_fields_info(MeshInfo& info, const FieldsInfo& fields)
{
    info.cell_fields.clear();
    for (size_t i = 0; i < info.blocks.size(); ++i)
    {
        info.blocks[i].cell_fields = i < fields.blocks.size() ? fields.blocks[i] : std::vector<FieldInfo>{};
        for (const auto& f : info.blocks[i].cell_fields)
        {
            auto it = std::find_if(info.cell_fields.begin(), info.cell_fields.end(),
                                   [&](const FieldInfo& g) { return g.name == f.name; });
            if (it == info.cell_fields.end())
            {
                info.cell_fields.push_back(f);
            }
            else
            {
                it->tuples += f.tuples;
                it->ranges.merge(f.ranges);
            }
        }
    }
    std::sort(info.cell_fields.begin(), info.cell_fields.end(),
              [](const FieldInfo& a, const FieldInfo& b) { return a.name < b.name; });
    info.point_fields = fields.point_fields;
    info.field_data = fields.field_data;
}

MeshInfo describe_mesh(const proc::Mesh64& mesh)
{
    MeshInfo info;
    info.num_points = proc::num_points(mesh);
    info.blocks.reserve(mesh.cell_blocks.size());
    for (const auto& block : mesh.cell_blocks)
    {
        MeshInfo::Block b;
        b.name = block.name;
        b.element_type = block.element_type.get_friendly_name();
        if (block.element_type.order > 1)
        {
            b.element_type += " (order " + std::to_string(block.element_type.order) + ")";
        }
        b.num_cells = proc::num_cells(block);
        b.supported = proc::is_supported(block.element_type);
        info.num_cells += b.num_cells;
        info.blocks.push_back(std::move(b));
    }
    update_mesh_fields_info(info, describe_fields(mesh));
    // Of what is drawn: files can have points that no cell uses (the centers of arcs, for example), and they may be far
    // away from everything else.
    proc::validate_connectivity(mesh);
    for (size_t block = 0; block < mesh.cell_blocks.size(); ++block)
    {
        const proc::Aabb part = proc::compute_bounds(mesh, block);
        if (part.valid())
        {
            info.bounds.extend(part.min);
            info.bounds.extend(part.max);
        }
    }
    if (!info.bounds.valid())
    {
        info.bounds = proc::compute_bounds(mesh);
    }
    return info;
}

} // namespace mesh_tools::viewer

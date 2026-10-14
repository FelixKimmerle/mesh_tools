#include "mesh_loader.hpp"

#include "core/topology/element_topology.hpp"
#include "formats/io_vtu.hpp"
#include "mesh_io.hpp"

#include <algorithm>
#include <cctype>
#include <complex>
#include <mutex>
#include <stdexcept>

namespace mesh_tools::viewer
{

namespace
{

template <typename T> std::string type_name()
{
    if constexpr (std::is_same_v<T, std::complex<double>>)
        return "Complex128";
    else if constexpr (std::is_floating_point_v<T>)
        return "Float" + std::to_string(sizeof(T) * 8);
    else if constexpr (std::is_signed_v<T>)
        return "Int" + std::to_string(sizeof(T) * 8);
    else
        return "UInt" + std::to_string(sizeof(T) * 8);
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
        result.push_back(describe_field(field));
    std::sort(result.begin(), result.end(), [](const FieldInfo& a, const FieldInfo& b) { return a.name < b.name; });
    return result;
}

} // namespace

void register_mesh_formats()
{
    static std::once_flag once;
    std::call_once(once, [] { io::vtu::register_format(); });
}

std::vector<std::string> readable_extensions()
{
    register_mesh_formats();
    std::vector<std::string> result;
    for (const auto& [ext, reader] : io::FormatRegistry::readers())
        result.push_back(ext);
    std::sort(result.begin(), result.end());
    return result;
}

proc::Mesh64 load_mesh_file(const std::filesystem::path& path)
{
    register_mesh_formats();
    if (!std::filesystem::exists(path))
        throw std::runtime_error("File not found: " + path.string());

    std::string ext = path.extension().string();
    if (!ext.empty())
        ext.erase(0, 1);
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return char(std::tolower(c)); });
    if (!io::FormatRegistry::readers().contains(ext))
        throw std::runtime_error("Unsupported file format '." + ext + "': " + path.string());

    DynamicMesh mesh = io::read(path.string(), {{"skip_unsupported_cells", true}});
    return mesh.cast<int64_t, double>();
}

MeshInfo describe_mesh(const proc::Mesh64& mesh)
{
    MeshInfo info;
    info.num_points = proc::num_points(mesh);
    for (const auto& block : mesh.cell_blocks)
    {
        MeshInfo::Block b;
        b.name = block.name;
        b.element_type = block.element_type.get_friendly_name();
        if (block.element_type.order > 1)
            b.element_type += " (order " + std::to_string(block.element_type.order) + ")";
        b.num_cells = proc::num_cells(block);
        b.supported = proc::is_supported(block.element_type);
        b.cell_fields = describe_fields(block.cell_data);
        info.num_cells += b.num_cells;
        info.blocks.push_back(std::move(b));
    }
    // Cell data of the whole mesh: union over the blocks, ranges merged.
    for (const auto& b : info.blocks)
        for (const auto& f : b.cell_fields)
        {
            auto it = std::find_if(info.cell_fields.begin(), info.cell_fields.end(),
                                   [&](const FieldInfo& g) { return g.name == f.name; });
            if (it == info.cell_fields.end())
                info.cell_fields.push_back(f);
            else
            {
                it->tuples += f.tuples;
                it->ranges.merge(f.ranges);
            }
        }
    std::sort(info.cell_fields.begin(), info.cell_fields.end(),
              [](const FieldInfo& a, const FieldInfo& b) { return a.name < b.name; });
    info.point_fields = describe_fields(mesh.point_data);
    info.field_data = describe_fields(mesh.field_data);
    info.bounds = proc::compute_bounds(mesh);
    return info;
}

} // namespace mesh_tools::viewer

#pragma once

#include "core/cell_geometry.hpp"
#include "core/mesh_types.hpp"
#include "field_values.hpp"
#include "time_series.hpp"

#include <algorithm>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

// Summary of a data array for the UI.
struct FieldInfo
{
    std::string name;
    std::string type; // "Float64", "Int32", "Complex128", ...
    size_t components = 1;
    size_t tuples = 0;
    bool complex = false;
    FieldRanges ranges; // per component + magnitude (complex: of |z|)
};

// Summary of a mesh for the UI.
struct MeshInfo
{
    struct Block
    {
        std::string name;
        std::string element_type;
        size_t num_cells = 0;
        bool supported = true; // false: not rendered (e.g. higher-order elements)
        std::vector<FieldInfo> cell_fields;
    };

    size_t num_points = 0;
    size_t num_cells = 0;
    std::vector<Block> blocks;
    std::vector<FieldInfo> point_fields;
    std::vector<FieldInfo> cell_fields; // union over the blocks (ranges merged)
    std::vector<FieldInfo> field_data;

    const FieldInfo* find_field(bool point_data, const std::string& name) const
    {
        for (const auto& f : point_data ? point_fields : cell_fields)
        {
            if (f.name == name)
            {
                return &f;
            }
        }
        return nullptr;
    }
    // Point or cell data that oscillates (Scene::animate_harmonic()).
    bool has_complex_fields() const
    {
        const auto complex = [](const FieldInfo& f) { return f.complex; };
        return std::any_of(point_fields.begin(), point_fields.end(), complex) ||
               std::any_of(cell_fields.begin(), cell_fields.end(), complex);
    }
    proc::Aabb bounds;
};

// Summary of a mesh: sizes, blocks, data arrays with their ranges, bounds.
// Reads every value once (ranges), so run it on a worker thread for big meshes.
MeshInfo describe_mesh(const proc::Mesh64& mesh);

// The field summaries of a mesh or a time step. Reads every value as well.
struct FieldsInfo
{
    std::vector<std::vector<FieldInfo>> blocks; // cell data
    std::vector<FieldInfo> point_fields;
    std::vector<FieldInfo> field_data;
};
FieldsInfo describe_fields(const proc::Mesh64& mesh);
FieldsInfo describe_fields(const TimeStep& step);

// Refreshes only the field summaries (point_fields, cell_fields, per-block cell_fields,
// field_data) without recomputing bounds or block topology metadata (for time-step switches).
void update_mesh_fields_info(MeshInfo& info, const FieldsInfo& fields);

} // namespace mesh_tools::viewer

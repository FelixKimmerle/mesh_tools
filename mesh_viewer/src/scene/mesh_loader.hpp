#pragma once

#include "core/cell_geometry.hpp"
#include "core/mesh_types.hpp"
#include "field_values.hpp"

#include <filesystem>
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
            if (f.name == name)
                return &f;
        return nullptr;
    }
    proc::Aabb bounds;
};

// Registers all mesh_io formats (idempotent, thread-safe).
void register_mesh_formats();

// File extensions (without dot, lower case) mesh_io can read.
std::vector<std::string> readable_extensions();

// Reads a mesh file with mesh_io and converts it to the mesh_proc working type.
// Cells mesh_io cannot represent are skipped (mesh_io logs a warning).
// Throws std::runtime_error with a readable message on failure.
proc::Mesh64 load_mesh_file(const std::filesystem::path& path);

MeshInfo describe_mesh(const proc::Mesh64& mesh);

} // namespace mesh_tools::viewer

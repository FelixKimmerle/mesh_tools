#pragma once

#include "core/mesh_types.hpp"
#include "scene_object.hpp"
#include "selection.hpp"
#include "vulkan/buffer.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace mesh_tools::viewer
{

// Marked nodes, edges, faces or cells of a mesh in one color with a legend label (e.g. from Python:
// sensors, a cut, the cells of a region). A scene item like a mesh: shown per view (View::hidden),
// removed with its mesh. Drawn at the mesh's true geometry (not shrunk in the exploded view), depth
// tested: on the surface, and inside with the exploded / transparent view.
struct MarkSet
{
    enum class Kind
    {
        Nodes,
        Edges,
        Faces,
        Cells,
    };

    ObjectId id = 0;
    ObjectId object = 0; // the mesh
    Kind kind = Kind::Nodes;
    std::string label;   // legend entry (empty: none)
    std::array<float, 4> color = {1.0f, 0.2f, 0.2f, 1.0f};
    float size = 0.0f; // nodes: diameter, edges: width (px); 0: a default
    bool visible = true;

    std::vector<uint64_t> nodes;
    std::vector<std::array<uint64_t, 2>> edges; // node pairs
    std::vector<std::vector<uint64_t>> faces; // node loops (cyclic order), any number of corners
    std::vector<proc::CellRef> cells;

    // GPU: nodes / edges as wire vertices (relative to the mesh's origin), faces / cells as triangles.
    Buffer vertices;
    uint32_t vertex_count = 0;
    GeometrySet geometry;

    size_t count() const
    {
        switch (kind)
        {
        case Kind::Nodes:
            return nodes.size();
        case Kind::Edges:
            return edges.size();
        case Kind::Faces:
            return faces.size();
        case Kind::Cells:
            break;
        }
        return cells.size();
    }
};

} // namespace mesh_tools::viewer

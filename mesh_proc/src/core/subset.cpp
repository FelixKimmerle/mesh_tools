#include "subset.hpp"

#include <stdexcept>
#include <unordered_map>

namespace mesh_tools::proc
{

Mesh64 extract_cells(const Mesh64& mesh, std::span<const CellRef> cells)
{
    Mesh64 sub;
    sub.cell_blocks.resize(mesh.cell_blocks.size());
    for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
    {
        sub.cell_blocks[b].name = mesh.cell_blocks[b].name;
        sub.cell_blocks[b].element_type = mesh.cell_blocks[b].element_type;
    }

    std::unordered_map<int64_t, int64_t> new_id; // old point -> new point
    for (const CellRef& c : cells)
    {
        if (c.block >= mesh.cell_blocks.size() || c.cell >= num_cells(mesh.cell_blocks[c.block]))
        {
            throw std::out_of_range("extract_cells: cell reference out of range");
        }
        auto& conn = sub.cell_blocks[c.block].connectivity;
        for (int64_t node : cell_nodes(mesh.cell_blocks[c.block], c.cell))
        {
            const auto [it, inserted] = new_id.try_emplace(node, static_cast<int64_t>(sub.points.size() / 3));
            if (inserted)
            {
                sub.points.insert(sub.points.end(), mesh.points.begin() + 3 * node, mesh.points.begin() + 3 * node + 3);
            }
            conn.push_back(it->second);
        }
    }
    return sub;
}

} // namespace mesh_tools::proc

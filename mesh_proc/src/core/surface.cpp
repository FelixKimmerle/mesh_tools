#include "surface.hpp"

#include "topology/extraction.hpp"

namespace mesh_tools::proc
{

namespace
{

// Surface mesh made of the given faces (see extract_surface()).
Mesh64 faces_to_mesh(const Mesh64& mesh, const std::vector<Face>& faces)
{
    Mesh64 result;
    result.points = mesh.points;
    result.point_data = mesh.point_data;
    result.field_data = mesh.field_data;

    Mesh64::CellBlock tris{"boundary_triangles", elements::Triangle, {}, {}};
    Mesh64::CellBlock quads{"boundary_quads", elements::Quad, {}, {}};
    std::vector<int64_t> tri_block_ids, tri_cell_ids, quad_block_ids, quad_cell_ids;

    for (const auto& face : faces)
    {
        if (face.num_nodes == 3)
        {
            tris.connectivity.insert(tris.connectivity.end(), face.nodes.begin(), face.nodes.begin() + 3);
            tri_block_ids.push_back(face.cell.block);
            tri_cell_ids.push_back(static_cast<int64_t>(face.cell.cell));
        }
        else if (face.num_nodes == 4)
        {
            // Face loops are rings (0-1-2-3); quads are stored in prism order.
            const auto& n = face.nodes;
            quads.connectivity.insert(quads.connectivity.end(), {n[0], n[1], n[3], n[2]});
            quad_block_ids.push_back(face.cell.block);
            quad_cell_ids.push_back(static_cast<int64_t>(face.cell.cell));
        }
    }

    auto add_ids = [](Mesh64::CellBlock& block, std::vector<int64_t>&& block_ids, std::vector<int64_t>&& cell_ids) {
        block.cell_data["original_block_id"] = Field{"original_block_id", 1, std::move(block_ids)};
        block.cell_data["original_cell_id"] = Field{"original_cell_id", 1, std::move(cell_ids)};
    };

    if (!tris.connectivity.empty())
    {
        add_ids(tris, std::move(tri_block_ids), std::move(tri_cell_ids));
        result.cell_blocks.push_back(std::move(tris));
    }
    if (!quads.connectivity.empty())
    {
        add_ids(quads, std::move(quad_block_ids), std::move(quad_cell_ids));
        result.cell_blocks.push_back(std::move(quads));
    }
    return result;
}

} // namespace

Mesh64 extract_surface(const Mesh64& mesh)
{
    validate_connectivity(mesh);
    return faces_to_mesh(mesh, extract_boundary_faces(mesh));
}

Mesh64 extract_cell_surfaces(const Mesh64& mesh)
{
    validate_connectivity(mesh);
    return faces_to_mesh(mesh, extract_cell_faces(mesh));
}

} // namespace mesh_tools::proc

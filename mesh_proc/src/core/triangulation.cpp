#include "triangulation.hpp"

#include "cell_geometry.hpp"
#include "field_utils.hpp"

namespace mesh_tools::proc
{

LocalTriangulation triangulate_loop(std::span<const Eigen::Vector3d> loop)
{
    LocalTriangulation result;
    if (loop.size() == 3)
    {
        result.count = 1;
        result.triangles[0] = {0, 1, 2};
    }
    else if (loop.size() == 4)
    {
        result.count = 2;
        const double d02 = (loop[2] - loop[0]).squaredNorm();
        const double d13 = (loop[3] - loop[1]).squaredNorm();
        if (d02 <= d13)
        {
            result.triangles[0] = {0, 1, 2};
            result.triangles[1] = {0, 2, 3};
        }
        else
        {
            result.triangles[0] = {0, 1, 3};
            result.triangles[1] = {1, 2, 3};
        }
    }
    return result;
}

LocalTriangulation triangulate_face(const Mesh64& mesh, const Face& face)
{
    std::array<Eigen::Vector3d, max_face_nodes> pts;
    for (uint8_t i = 0; i < face.num_nodes; ++i)
        pts[i] = point(mesh, face.nodes[i]);
    return triangulate_loop(std::span<const Eigen::Vector3d>(pts.data(), face.num_nodes));
}

std::vector<std::array<uint32_t, 3>> triangulate_convex_polygon(size_t num_nodes)
{
    std::vector<std::array<uint32_t, 3>> result;
    if (num_nodes < 3)
        return result;
    result.reserve(num_nodes - 2);
    for (uint32_t i = 1; i + 1 < num_nodes; ++i)
        result.push_back({0, i, i + 1});
    return result;
}

Mesh64 triangulate(const Mesh64& mesh)
{
    Mesh64 result;
    result.points = mesh.points;
    result.point_data = mesh.point_data;
    result.field_data = mesh.field_data;

    for (const auto& block : mesh.cell_blocks)
    {
        if (!(block.element_type == elements::Quad))
        {
            result.cell_blocks.push_back(block);
            continue;
        }

        Mesh64::CellBlock tri_block;
        tri_block.name = block.name;
        tri_block.element_type = elements::Triangle;

        const size_t n = num_cells(block);
        tri_block.connectivity.reserve(n * 6);
        std::vector<uint64_t> source_cells;
        source_cells.reserve(n * 2);

        for (uint64_t c = 0; c < n; ++c)
        {
            const auto nodes = cell_nodes(block, c);
            // Quad nodes are stored in prism order; the polygon loop is 0-1-3-2.
            const std::array<int64_t, 4> loop = {nodes[0], nodes[1], nodes[3], nodes[2]};
            const std::array<Eigen::Vector3d, 4> pts = {point(mesh, loop[0]), point(mesh, loop[1]),
                                                        point(mesh, loop[2]), point(mesh, loop[3])};
            const auto tris = triangulate_loop(pts);
            for (uint8_t t = 0; t < tris.count; ++t)
            {
                for (uint8_t k : tris.triangles[t])
                    tri_block.connectivity.push_back(loop[k]);
                source_cells.push_back(c);
            }
        }

        for (const auto& [name, field] : block.cell_data)
            tri_block.cell_data[name] = gather_field(field, source_cells);

        result.cell_blocks.push_back(std::move(tri_block));
    }
    return result;
}

} // namespace mesh_tools::proc

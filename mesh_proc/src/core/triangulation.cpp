#include "triangulation.hpp"

#include "cell_geometry.hpp"
#include "field_utils.hpp"
#include "parallel/parallel.hpp"

namespace mesh_tools::proc
{

namespace
{
template <typename Vec> LocalTriangulation triangulate_loop_impl(std::span<const Vec> loop)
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
        if (quad_split_at_02(loop[0], loop[1], loop[2], loop[3]))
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
} // namespace

LocalTriangulation triangulate_loop(std::span<const Eigen::Vector3d> loop)
{
    return triangulate_loop_impl(loop);
}

LocalTriangulation triangulate_loop(std::span<const Eigen::Vector3f> loop)
{
    return triangulate_loop_impl(loop);
}

LocalTriangulation triangulate_face(const Mesh64& mesh, const Face& face)
{
    std::array<Eigen::Vector3d, max_face_nodes> pts;
    for (uint8_t i = 0; i < face.num_nodes; ++i)
    {
        pts[i] = point(mesh, face.nodes[i]);
    }
    return triangulate_loop(std::span<const Eigen::Vector3d>(pts.data(), face.num_nodes));
}

std::vector<std::array<uint32_t, 3>> triangulate_convex_polygon(size_t num_nodes)
{
    std::vector<std::array<uint32_t, 3>> result;
    if (num_nodes < 3)
    {
        return result;
    }
    result.reserve(num_nodes - 2);
    for (uint32_t i = 1; i + 1 < num_nodes; ++i)
    {
        result.push_back({0, i, i + 1});
    }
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

        // Every quad becomes exactly two triangles, so each cell writes its own slots (parallel).
        const size_t n = num_cells(block);
        tri_block.connectivity.resize(n * 6);
        std::vector<uint64_t> source_cells(n * 2);
        parallel::for_each_index(n, [&](size_t c) {
            const auto nodes = cell_nodes(block, c);
            // Quad nodes are stored in prism order; the polygon loop is 0-1-3-2.
            const std::array<int64_t, 4> loop = {nodes[0], nodes[1], nodes[3], nodes[2]};
            const std::array<Eigen::Vector3d, 4> pts = {point(mesh, loop[0]), point(mesh, loop[1]),
                                                        point(mesh, loop[2]), point(mesh, loop[3])};
            const auto tris = triangulate_loop(pts);
            for (uint8_t t = 0; t < 2; ++t)
            {
                for (uint8_t k = 0; k < 3; ++k)
                {
                    tri_block.connectivity[6 * c + 3 * t + k] = loop[tris.triangles[t][k]];
                }
                source_cells[2 * c + t] = c;
            }
        });

        for (const auto& [name, field] : block.cell_data)
        {
            tri_block.cell_data[name] = gather_field(field, source_cells);
        }

        result.cell_blocks.push_back(std::move(tri_block));
    }
    return result;
}

} // namespace mesh_tools::proc

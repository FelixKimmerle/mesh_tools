#include "cell_geometry.hpp"

namespace mesh_tools::proc
{

Aabb compute_bounds(const Mesh64& mesh)
{
    Aabb box;
    const size_t n = num_points(mesh);
    for (size_t i = 0; i < n; ++i)
        box.extend(point(mesh, static_cast<int64_t>(i)));
    return box;
}

Eigen::Vector3d polygon_center(const Mesh64& mesh, std::span<const int64_t> loop)
{
    Eigen::Vector3d c = Eigen::Vector3d::Zero();
    if (loop.empty())
        return c;
    for (int64_t n : loop)
        c += point(mesh, n);
    return c / static_cast<double>(loop.size());
}

Eigen::Vector3d cell_center(const Mesh64& mesh, CellRef cell)
{
    return polygon_center(mesh, cell_nodes(mesh.cell_blocks.at(cell.block), cell.cell));
}

std::vector<std::vector<Eigen::Vector3d>> compute_cell_centers(const Mesh64& mesh)
{
    std::vector<std::vector<Eigen::Vector3d>> result(mesh.cell_blocks.size());
    for (size_t b = 0; b < mesh.cell_blocks.size(); ++b)
    {
        const auto& block = mesh.cell_blocks[b];
        const size_t n = num_cells(block);
        result[b].resize(n);
        for (uint64_t c = 0; c < n; ++c)
            result[b][c] = polygon_center(mesh, cell_nodes(block, c));
    }
    return result;
}

Eigen::Vector3d polygon_normal(const Mesh64& mesh, std::span<const int64_t> loop)
{
    Eigen::Vector3d n = Eigen::Vector3d::Zero();
    for (size_t i = 0; i < loop.size(); ++i)
    {
        const Eigen::Vector3d a = point(mesh, loop[i]);
        const Eigen::Vector3d b = point(mesh, loop[(i + 1) % loop.size()]);
        n.x() += (a.y() - b.y()) * (a.z() + b.z());
        n.y() += (a.z() - b.z()) * (a.x() + b.x());
        n.z() += (a.x() - b.x()) * (a.y() + b.y());
    }
    const double len = n.norm();
    return len > 0.0 ? Eigen::Vector3d(n / len) : Eigen::Vector3d::Zero();
}

} // namespace mesh_tools::proc

#include "cell_geometry.hpp"

#include "core/topology/element_boundary.hpp"
#include "parallel/parallel.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace mesh_tools::proc
{

Aabb compute_bounds(const Mesh64& mesh)
{
    std::vector<Aabb> partial(parallel::thread_count());
    parallel::for_chunks(num_points(mesh), [&](size_t begin, size_t end, size_t c) {
        for (size_t i = begin; i < end; ++i)
        {
            partial[c].extend(point(mesh, static_cast<int64_t>(i)));
        }
    });
    Aabb box;
    for (const Aabb& p : partial)
    {
        if (p.valid())
        {
            box.extend(p.min);
            box.extend(p.max);
        }
    }
    return box;
}

Aabb compute_bounds(const Mesh64& mesh, std::span<const CellRef> cells)
{
    Aabb box;
    for (const CellRef& ref : cells)
    {
        const auto& block = mesh.cell_blocks.at(ref.block);
        if (ref.cell >= num_cells(block))
        {
            throw std::out_of_range("compute_bounds: cell " + std::to_string(ref.cell) + " of block " +
                                    std::to_string(ref.block) + " does not exist");
        }
        for (int64_t node : cell_nodes(block, ref.cell))
        {
            box.extend(point(mesh, node));
        }
    }
    return box;
}

Aabb compute_bounds(const Mesh64& mesh, size_t block_index)
{
    const auto& block = mesh.cell_blocks.at(block_index);
    std::vector<Aabb> partial(parallel::thread_count());
    parallel::for_chunks(num_cells(block), [&](size_t begin, size_t end, size_t c) {
        for (size_t cell = begin; cell < end; ++cell)
        {
            for (int64_t node : cell_nodes(block, cell))
            {
                partial[c].extend(point(mesh, node));
            }
        }
    });
    Aabb box;
    for (const Aabb& p : partial)
    {
        if (p.valid())
        {
            box.extend(p.min);
            box.extend(p.max);
        }
    }
    return box;
}

Eigen::Vector3d polygon_center(const Mesh64& mesh, std::span<const int64_t> loop)
{
    Eigen::Vector3d c = Eigen::Vector3d::Zero();
    if (loop.empty())
    {
        return c;
    }
    for (int64_t n : loop)
    {
        c += point(mesh, n);
    }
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
        parallel::for_each_index(n, [&](size_t c) { result[b][c] = polygon_center(mesh, cell_nodes(block, c)); });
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

std::vector<spatial::Aabb> cell_boxes(const Mesh64& mesh, const Eigen::Vector3d& origin)
{
    size_t total = 0;
    for (const auto& block : mesh.cell_blocks)
    {
        total += num_cells(block);
    }
    std::vector<spatial::Aabb> boxes(total);
    size_t first = 0;
    for (const auto& block : mesh.cell_blocks)
    {
        const size_t n = num_cells(block);
        parallel::for_each_index(
            n,
            [&](size_t c) {
                spatial::Aabb& box = boxes[first + c];
                for (int64_t node : cell_nodes(block, c))
                {
                    box.extend((point(mesh, node) - origin).cast<float>());
                }
            },
            4096);
        first += n;
    }
    return boxes;
}

double mean_edge_length(const Mesh64& mesh)
{
    double sum = 0.0;
    size_t count = 0;
    for (const auto& block : mesh.cell_blocks)
    {
        const auto edges = edge_node_pairs(block.element_type);
        if (edges.empty())
        {
            continue;
        }
        std::vector<double> partial(parallel::thread_count(), 0.0);
        parallel::for_chunks(num_cells(block), [&](size_t begin, size_t end, size_t chunk) {
            double s = 0.0;
            for (size_t c = begin; c < end; ++c)
            {
                const auto nodes = cell_nodes(block, c);
                for (const auto& e : edges)
                {
                    s += (point(mesh, nodes[e[0]]) - point(mesh, nodes[e[1]])).norm();
                }
            }
            partial[chunk] += s;
        });
        for (double s : partial)
        {
            sum += s;
        }
        count += num_cells(block) * edges.size();
    }
    return count > 0 ? sum / double(count) : 0.0;
}

} // namespace mesh_tools::proc

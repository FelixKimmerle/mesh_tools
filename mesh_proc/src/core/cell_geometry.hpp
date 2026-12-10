#pragma once

#include "core/mesh_types.hpp"
#include "core/spatial/ray.hpp"

#include <Eigen/Dense>
#include <limits>
#include <span>
#include <vector>

namespace mesh_tools::proc
{

// Axis-aligned bounding box. Empty (invalid) until a point is added.
struct Aabb
{
    Eigen::Vector3d min = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
    Eigen::Vector3d max = Eigen::Vector3d::Constant(-std::numeric_limits<double>::infinity());

    bool valid() const
    {
        return (min.array() <= max.array()).all();
    }
    void extend(const Eigen::Vector3d& p)
    {
        min = min.cwiseMin(p);
        max = max.cwiseMax(p);
    }
    Eigen::Vector3d center() const
    {
        return 0.5 * (min + max);
    }
    Eigen::Vector3d extent() const
    {
        return max - min;
    }
    double radius() const
    {
        return 0.5 * extent().norm();
    }
};

inline Eigen::Vector3d point(const Mesh64& mesh, int64_t node)
{
    return Eigen::Vector3d(mesh.points[3 * node + 0], mesh.points[3 * node + 1], mesh.points[3 * node + 2]);
}

// Bounding box of all mesh points.
Aabb compute_bounds(const Mesh64& mesh);
// Bounding box of the nodes of the given cells (empty for none). Throws std::out_of_range for
// a block or cell that does not exist.
Aabb compute_bounds(const Mesh64& mesh, std::span<const CellRef> cells);
// Bounding box of the nodes of all cells of one cell block (empty for an empty block).
// Parallel. Throws std::out_of_range for a block that does not exist.
Aabb compute_bounds(const Mesh64& mesh, size_t block);

// Vertex average of one cell.
Eigen::Vector3d cell_center(const Mesh64& mesh, CellRef cell);

// Vertex averages of all cells: result[block][cell].
std::vector<std::vector<Eigen::Vector3d>> compute_cell_centers(const Mesh64& mesh);

// Bounding boxes of all cells, in global cell order (block 0 first, then block 1,
// ...), in float relative to `origin` (keeps float precision for meshes far from
// the coordinate origin). The box of a cell also contains every point of the
// cell scaled about its vertex average (e.g. an exploded view). Parallel.
std::vector<spatial::Aabb> cell_boxes(const Mesh64& mesh, const Eigen::Vector3d& origin = Eigen::Vector3d::Zero());

// Mean length of the edges of all cells, every cell counting its own edges (a
// typical element size). 0 without edges. Parallel.
double mean_edge_length(const Mesh64& mesh);

// Vertex average of a polygon loop.
Eigen::Vector3d polygon_center(const Mesh64& mesh, std::span<const int64_t> loop);

// Unit normal of a (possibly non-planar) polygon loop using Newell's method.
// Counter-clockwise loops give normals pointing towards the viewer.
// Returns the zero vector for degenerate polygons.
Eigen::Vector3d polygon_normal(const Mesh64& mesh, std::span<const int64_t> loop);

} // namespace mesh_tools::proc

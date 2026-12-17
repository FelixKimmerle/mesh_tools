#pragma once

// Surface meshes: meshes made of line cells (curves; "2D" when they lie in the z = 0 plane) or
// of triangles and quads (surfaces in space), the boundary meshes of boundary element methods
// and the interfaces between regions.
//
// Domains: the optional int32 cell data `dom_minus` / `dom_plus` give the region on either side
// of every cell. The cell normal points out of dom_minus into dom_plus:
//   triangle (a, b, c):           n = (b - a) x (c - a)
//   quad, loop (a, b, c, d):      n of the bilinear map (dx/du x dx/dv), the loop being the
//                                 mesh_io nodes 0 1 3 2 (mesh_io stores quads in prism order)
//   line (a, b) in the xy-plane:  n = (t_y, -t_x), t = b - a (counter-clockwise loops point out)
// Operations that reverse cells (flip_orientation) swap the two fields.
//
// Cells are numbered globally over the blocks (block 0 first), like MeshTopology's elements.

#include "core/mesh_types.hpp"

#include <Eigen/Dense>

#include <array>
#include <cstdint>
#include <span>
#include <vector>

namespace mesh_tools::proc
{

inline constexpr const char* dom_minus_field = "dom_minus";
inline constexpr const char* dom_plus_field = "dom_plus";

// True if every cell is a line, or every cell is a triangle / quad (point cells are ignored).
bool is_surface_mesh(const Mesh64& mesh);

// 2 for a mesh of line cells (curves), 3 for triangles / quads. Throws for other meshes.
int surface_dim(const Mesh64& mesh);

// A cell as a polygon loop in cyclic order (2, 3 or 4 nodes; quads converted from prism order).
struct CellLoop
{
    uint8_t num_nodes = 0;
    std::array<int64_t, 4> nodes{};
    std::span<const int64_t> loop() const
    {
        return {nodes.data(), num_nodes};
    }
};
CellLoop cell_loop(const Mesh64& mesh, CellRef cell);

// All line / triangle / quad cells in global order, with their CellRef.
std::vector<std::pair<CellRef, CellLoop>> surface_cells(const Mesh64& mesh);

// Per-cell geometry of line / triangle / quad cells:
//   measure:  length or area (quads: 3x3 Gauss rule on the bilinear map, exact when flat)
//   normal:   unit normal at the cell center (orientation as above)
//   diameter: largest distance between two nodes
double cell_measure(const Mesh64& mesh, CellRef cell);
// (the same for a loop given by its 2, 3 or 4 points in cyclic order: for solvers that keep
// their own cell storage)
double loop_measure(std::span<const Eigen::Vector3d> points);
Eigen::Vector3d loop_normal(std::span<const Eigen::Vector3d> points);
double loop_diameter(std::span<const Eigen::Vector3d> points);
Eigen::Vector3d cell_normal(const Mesh64& mesh, CellRef cell);
double cell_diameter(const Mesh64& mesh, CellRef cell);

// The domain fields of one cell (throws if the mesh has none).
std::pair<int32_t, int32_t> cell_domains(const Mesh64& mesh, CellRef cell);

// Signed volume (surfaces) or area (curves) of the region `domain`, from the cells with that
// domain on one side (divergence theorem). Positive when the normals point out of it.
double enclosed_volume(const Mesh64& mesh, int32_t domain);

// Sum of the cell measures.
double total_measure(const Mesh64& mesh);

// A surface mesh from polygon loops in cyclic order (2 nodes: line, 3: triangle, 4: quad) with the
// domain on either side of every cell.
Mesh64 surface_mesh_from_loops(std::span<const Eigen::Vector3d> points, std::span<const CellLoop> cells,
                               std::span<const int32_t> dom_minus, std::span<const int32_t> dom_plus);

// ---- Mesh -> Mesh ---------------------------------------------------------------------------
// Results have one block per cell type (line, triangle, quad, in that order). Cell data is kept
// (repeated for split cells) when every block has the field with the same type; point data is
// kept where the points are (not by refine_uniform, which adds points).

// Every cell reversed; dom_minus / dom_plus swapped.
Mesh64 flip_orientation(const Mesh64& mesh);

// Cells reversed where flip[c] is set (global cell order), with the given domains on either
// side of every cell (after reversing).
Mesh64 reoriented(const Mesh64& mesh, std::span<const bool> flip, std::span<const int32_t> dom_minus,
                  std::span<const int32_t> dom_plus);

// Disjoint union (no points merged); data present in both meshes with the same type is kept.
Mesh64 merge(const Mesh64& a, const Mesh64& b);

// Points scaled about the origin, then shifted: x -> scale x + shift.
Mesh64 transformed(const Mesh64& mesh, double scale, const Eigen::Vector3d& shift);
// x -> A x + shift (rotation, scaling, shear). A mirror (det A < 0) turns the normals around:
// follow it with flip_orientation to keep them pointing out.
Mesh64 transformed(const Mesh64& mesh, const Eigen::Matrix3d& A, const Eigen::Vector3d& shift);
// rotation by `angle` (radians, right-handed) about the unit `axis` (Rodrigues)
Eigen::Matrix3d rotation_matrix(const Eigen::Vector3d& axis, double angle);

// The same cells with dom_minus / dom_plus set to the given values everywhere.
Mesh64 with_domains(const Mesh64& mesh, int32_t dom_minus, int32_t dom_plus);

// Uniform ("red") refinement: lines into 2, triangles into 4 (edge midpoints), quads into 4
// (edge midpoints and the vertex average). Midpoints are shared between neighbouring cells.
Mesh64 refine_uniform(const Mesh64& mesh);

} // namespace mesh_tools::proc

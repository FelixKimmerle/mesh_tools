#pragma once
// The boundary mesh mesh_bem computes on: line segments in the plane (2D problems) or
// triangles / quadrilaterals in space (3D problems). Pure data, no behaviour beyond
// small accessors; algorithms live in free functions (topology.hpp, generators.hpp).
//
// Orientation convention
//   triangle (a,b,c):  n = (b-a) x (c-a) / |...|
//   quad (a,b,c,d):    cyclic (VTK) order, n from the bilinear map dx/du x dx/dv
//   segment (a,b) in the xy-plane: t = b-a, n = (t_y, -t_x)/|t|
//                      (a counter-clockwise loop has outward normals)
// Every cell separates two domains: dom_minus (the normal points out of it) and
// dom_plus (the normal points into it). Domain 0 is, by convention, the unbounded
// exterior domain (air), but nothing in the core depends on that.
#include <mesh_bem/core/vec.hpp>

#include <array>
#include <memory>
#include <vector>

namespace mesh_tools::bem
{

enum class CellType : std::uint8_t
{
    Seg2 = 0,
    Tri3 = 1,
    Quad4 = 2
};

inline constexpr int num_vertices(CellType t)
{
    return t == CellType::Seg2 ? 2 : (t == CellType::Tri3 ? 3 : 4);
}

struct Mesh
{
    int dim = 3; // ambient dimension: 2 (curves in the xy-plane) or 3 (surfaces)
    std::vector<Vec3> nodes;
    std::vector<CellType> types;
    std::vector<std::array<int, 4>> cells; // unused slots are -1
    std::vector<int> dom_minus;            // domain on the side the normal points away from
    std::vector<int> dom_plus;             // domain the normal points into

    size_t num_nodes() const
    {
        return nodes.size();
    }
    size_t num_cells() const
    {
        return cells.size();
    }
    int nverts(size_t c) const
    {
        return num_vertices(types[c]);
    }
    void add_cell(CellType t, std::array<int, 4> v, int dminus = 1, int dplus = 0)
    {
        types.push_back(t);
        cells.push_back(v);
        dom_minus.push_back(dminus);
        dom_plus.push_back(dplus);
    }
    // all domain ids appearing in dom_minus / dom_plus, sorted
    std::vector<int> domains() const;
    // the cells adjacent to domain d and the sign of their normal w.r.t. d
    // (+1: the normal points out of d)
    std::vector<std::pair<int, int>> boundary_of(int domain) const;
    void validate() const; // throws on inconsistent data
};

using MeshPtr = std::shared_ptr<const Mesh>;

// Small geometric helpers (the geometry of mesh_proc's surface_mesh.hpp on the cell's points)
Vec3 cell_center(const Mesh& m, size_t c);
double cell_diameter(const Mesh& m, size_t c);
double cell_measure(const Mesh& m, size_t c); // length or area (quads: Gauss 3x3)
Vec3 cell_normal(const Mesh& m, size_t c);    // at the cell center
double total_measure(const Mesh& m);
// signed volume enclosed by the cells with dom_minus == d (3D) / area (2D)
double enclosed_volume(const Mesh& m, int domain);

// Mesh editing (pure functions returning a new mesh; mesh_proc's surface operations, see
// mesh_proc/src/core/surface/surface_mesh.hpp; cells come back grouped by type)
Mesh flip_orientation(const Mesh& m);     // reverses every cell, swaps domains
Mesh merge(const Mesh& a, const Mesh& b); // disjoint union (no node merging)
Mesh transformed(const Mesh& m, double scale, Vec3 shift);
Mesh with_domains(const Mesh& m, int dminus, int dplus);
Mesh refine_uniform(const Mesh& m); // red refinement (tri: 4, quad: 4, seg: 2)

} // namespace mesh_tools::bem

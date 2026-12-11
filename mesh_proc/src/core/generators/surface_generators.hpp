#pragma once

// Surface meshes with known geometry and topology: for tests, examples and benchmarks, and as
// boundary meshes for boundary element methods. Every closed mesh is oriented with outward
// normals, and the cells carry the domains on either side (int32 cell data dom_minus = the
// enclosed region `inside`, dom_plus = `outside`, see surface_mesh.hpp).
//
// Curves (circle, annulus, rectangle) lie in the z = 0 plane and are counter-clockwise around
// the region they enclose.

#include "core/mesh_types.hpp"

#include <Eigen/Dense>

namespace mesh_tools::proc::gen
{

// 3D surfaces --------------------------------------------------------------------------------

// Icosahedron refined `level` times, projected onto the sphere: 20 * 4^level triangles.
Mesh64 icosphere(double radius, int level, const Eigen::Vector3d& center = Eigen::Vector3d::Zero(), int inside = 1,
                 int outside = 0);

// Octahedron refined `level` times, projected onto the sphere: 8 * 4^level triangles
// (levels 2..5 give 128, 512, 2048, 8192 triangles).
Mesh64 octasphere(double radius, int level, const Eigen::Vector3d& center = Eigen::Vector3d::Zero(), int inside = 1,
                  int outside = 0);

// The cube [-1, 1]^3 with n x n quads per face, projected onto the sphere. With `mixed`, every
// second quad is split into two triangles (meshes with triangle / quad neighbours).
Mesh64 cubesphere(double radius, int n, bool mixed = false, const Eigen::Vector3d& center = Eigen::Vector3d::Zero(),
                  int inside = 1, int outside = 0);

// The surface of the box [lo, hi] with nx x ny x nz quads (or two triangles per quad).
Mesh64 box(const Eigen::Vector3d& lo, const Eigen::Vector3d& hi, int nx, int ny, int nz, bool triangles = false,
           int inside = 1, int outside = 0);

// Torus around the z axis: major radius R, minor radius r, nu x nv quads (or two triangles
// per quad). Genus 1.
Mesh64 torus(double R, double r, int nu, int nv, bool triangles = true,
             const Eigen::Vector3d& center = Eigen::Vector3d::Zero(), int inside = 1, int outside = 0);

// Latitude / longitude sphere: `longitude` x `latitude` subdivisions, triangles (fans at the
// poles), as used for quick test geometry in the viewer.
Mesh64 uv_sphere(int longitude, int latitude, double radius = 1.0,
                 const Eigen::Vector3d& center = Eigen::Vector3d::Zero(), int inside = 1, int outside = 0);

// Curves in the xy-plane -------------------------------------------------------------------

// Circle with n segments.
Mesh64 circle(double radius, int n, const Eigen::Vector3d& center = Eigen::Vector3d::Zero(), int inside = 1,
              int outside = 0);

// Annulus: the outer circle between `inside` and `outside`, the inner circle between `inside`
// and `hole` (normal into the hole).
Mesh64 annulus(double r_outer, double r_inner, int n_outer, int n_inner,
               const Eigen::Vector3d& center = Eigen::Vector3d::Zero(), int inside = 1, int outside = 0, int hole = 2);

// Rectangle [lo, hi] (x, y), nx segments along x and ny along y (at least 1 per side).
Mesh64 rectangle(const Eigen::Vector3d& lo, const Eigen::Vector3d& hi, int nx, int ny, int inside = 1, int outside = 0);

} // namespace mesh_tools::proc::gen

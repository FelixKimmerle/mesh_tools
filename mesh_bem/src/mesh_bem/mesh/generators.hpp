#pragma once
// Meshes with known geometry and topology for tests, examples and benchmarks: mesh_proc's
// generators (mesh_proc/src/core/generators/surface_generators.hpp) as solver meshes.
// All closed meshes have outward normals: dom_minus is the enclosed domain.
#include "mesh.hpp"

namespace mesh_tools::bem::gen
{

// 3D surfaces -----------------------------------------------------------------------
// icosahedron refined `level` times, projected onto the sphere (20*4^level triangles)
Mesh icosphere(double radius, int level, Vec3 center = {}, int inside = 1, int outside = 0);
// octahedron refined `level` times, projected onto the sphere (8*4^level triangles)
Mesh octasphere(double radius, int level, Vec3 center = {}, int inside = 1, int outside = 0);
// cube [-1,1]^3 with n x n quads per face projected onto the sphere; if `mixed`, every
// second quad is split into two triangles (tests tri/quad pairs)
Mesh cubesphere(double radius, int n, bool mixed = false, Vec3 center = {}, int inside = 1, int outside = 0);
// axis-aligned box surface with nx x ny x nz quads (or triangles if `triangles`)
Mesh box(Vec3 lo, Vec3 hi, int nx, int ny, int nz, bool triangles = false, int inside = 1, int outside = 0);
// torus around the z axis: major radius R, minor radius r, nu x nv cells
Mesh torus(double R, double r, int nu, int nv, bool triangles = true, Vec3 center = {}, int inside = 1,
           int outside = 0);

// 2D curves ------------------------------------------------------------------------
// circle, counter-clockwise (normal outward)
Mesh circle(double radius, int n, Vec3 center = {}, int inside = 1, int outside = 0);
// annulus: outer circle (inside -> outside) and inner circle bounding the hole
// (inside -> hole)
Mesh annulus(double r_outer, double r_inner, int n_outer, int n_inner, Vec3 center = {}, int inside = 1,
             int outside = 0, int hole = 2);
// rectangle with n segments per unit length (at least 1 per side)
Mesh rectangle(Vec3 lo, Vec3 hi, int nx, int ny, int inside = 1, int outside = 0);

} // namespace mesh_tools::bem::gen

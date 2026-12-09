#pragma once

namespace mesh_tools::test
{
// Runs the topology / triangulation tests; returns the number of failed checks.
int run_topology_tests();
// Gradient / glyph filters; returns the number of failed checks.
int run_filter_tests();
// Element boundaries from ElementType and MeshTopology ids; returns the number of failed checks.
int run_mesh_topology_tests();
// Surface generators, operations, oriented topology and cohomology; returns the number of failed checks.
int run_surface_tests();
} // namespace mesh_tools::test

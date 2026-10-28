#pragma once

namespace mesh_tools::test
{
// Runs the topology / triangulation tests; returns the number of failed checks.
int run_topology_tests();
// Gradient / glyph filters; returns the number of failed checks.
int run_filter_tests();
} // namespace mesh_tools::test

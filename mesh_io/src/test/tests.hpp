#pragma once

#include <filesystem>
#include <string>

namespace mesh_tools::test
{
// Scratch files written by the tests go to <repository>/tmp/mesh_io_test (ignored by
// git), never into res/.
inline std::string test_output_path(const std::string& name)
{
    const auto dir = std::filesystem::path(PROJECT_ROOT_DIR) / "tmp" / "mesh_io_test";
    std::filesystem::create_directories(dir);
    return (dir / name).string();
}

// Runs all VTU data I/O tests; returns the number of failed checks.
int run_vtu_tests();
// Runs all Exodus II & TimeSeries I/O tests; returns the number of failed checks.
int run_exodus_tests();
// Runs all Gmsh (.msh v2.2 / v4.1) I/O tests; returns the number of failed checks.
int run_gmsh_tests();
// Runs Legacy VTK, STL, OBJ, and PVD I/O tests; returns the number of failed checks.
int run_extra_format_tests();
} // namespace mesh_tools::test

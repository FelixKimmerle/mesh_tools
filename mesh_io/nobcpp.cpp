// Standalone nobcpp build for mesh_io (C++ library, tests, and Python extension).
//
// From inside mesh_io/:
//     c++ -std=c++20 -o nobcpp nobcpp.cpp     (once)
//     ./nobcpp release build mesh_io          Python extension
//     ./nobcpp release run mesh_io_test       C++ test suite
//     ./nobcpp tree                           inspect targets
//
// Also invoked from the repository root (or an extracted sdist) by the PEP 517
// Python packaging backend (`pip install .` / `uv pip install .` / `uv build`).

#include "../nobcpp.hpp"

#include "../mesh_common/mesh_common_build.hpp"
#include "mesh_io_build.hpp"

#include <filesystem>

int main(int argc, char** argv)
{
    const std::filesystem::path cwd = std::filesystem::weakly_canonical(std::filesystem::current_path());
    std::filesystem::path mesh_io_dir;
    std::filesystem::path root_dir;
    if (std::filesystem::is_directory(cwd / "mesh_io" / "src" / "core") &&
        std::filesystem::is_directory(cwd / "mesh_common" / "src" / "core"))
    {
        root_dir = cwd;
        mesh_io_dir = cwd / "mesh_io";
    }
    else if (std::filesystem::is_directory(cwd / "src" / "core") &&
             std::filesystem::is_directory(cwd.parent_path() / "mesh_common" / "src" / "core"))
    {
        mesh_io_dir = cwd;
        root_dir = cwd.parent_path();
    }
    else
    {
        const std::filesystem::path self_file = std::filesystem::weakly_canonical(std::filesystem::path(__FILE__));
        mesh_io_dir = self_file.parent_path();
        root_dir = mesh_io_dir.parent_path();
    }

#ifndef NOBCPP_NO_SELF_REBUILD
    nob::rebuild_self(__FILE__, argc, argv,
                      {(root_dir / "nobcpp.hpp").string(),
                       (root_dir / "mesh_common" / "mesh_common_build.hpp").string(),
                       (mesh_io_dir / "mesh_io_build.hpp").string()});
#endif

    const std::filesystem::path mesh_io_rel = std::filesystem::relative(mesh_io_dir, cwd);
    const std::filesystem::path common_rel = std::filesystem::relative(root_dir / "mesh_common", cwd);

    nob::Build b(argc, argv);
    b.build_dir = "build/nob";
    b.flags.std = 23;
    b.flags.defines = {"_USE_MATH_DEFINES", "PROJECT_ROOT_DIR=\"" + root_dir.generic_string() + "\""};

    auto common = mesh_tools_build::add_mesh_common(b.scope(common_rel), /*with_tests=*/false);
    mesh_tools_build::add_mesh_io(b.scope(mesh_io_rel), common, {.with_tests = true, .with_python = true});

    return b.run();
}

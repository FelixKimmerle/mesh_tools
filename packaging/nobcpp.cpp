// nobcpp build of the Python modules only (mesh_io, mesh_proc, mesh_bem): what the PEP 517
// backend (packaging/backend.py, `pip install .` / `uv build`) runs. No tests, examples or
// viewer, so neither Vulkan nor SDL is needed. Run from the repository root (or an extracted
// sdist):
//
//     c++ -std=c++20 -o build/nob/nobcpp_python packaging/nobcpp.cpp
//     build/nob/nobcpp_python release build mesh_io mesh_proc_python mesh_bem_python python_stubs
//
// The modules land in <build dir>/<profile>[-tags]/python/; that directory is also written to
// <build dir>/python_dir.txt, so the backend finds it whatever options changed the name.

#include "../nobcpp.hpp"

#include "../mesh_common/mesh_common_build.hpp"
#include "../mesh_io/mesh_io_build.hpp"
#include "../mesh_proc/mesh_proc_build.hpp"
// after mesh_io / mesh_proc: uses their target structs
#include "../mesh_bem/mesh_bem_build.hpp"

#include <filesystem>
#include <fstream>

int main(int argc, char** argv)
{
#ifndef NOBCPP_NO_SELF_REBUILD
    nob::rebuild_self(__FILE__, argc, argv,
                      {"nobcpp.hpp", "mesh_common/mesh_common_build.hpp", "mesh_io/mesh_io_build.hpp",
                       "mesh_proc/mesh_proc_build.hpp", "mesh_bem/mesh_bem_build.hpp"});
#endif
    namespace fs = std::filesystem;

    nob::Build b(argc, argv);
    b.build_dir = "build/nob";
    b.flags.std = 23;
    b.flags.defines = {"_USE_MATH_DEFINES", "PROJECT_ROOT_DIR=\"" + fs::current_path().generic_string() + "\""};
    if (nob::target_windows || b.toolchain().msvc_like())
    {
        b.flags.defines.insert(b.flags.defines.end(), {"NOMINMAX", "WIN32_LEAN_AND_MEAN", "_CRT_SECURE_NO_WARNINGS"});
    }

    auto common = mesh_tools_build::add_mesh_common(b.scope("mesh_common"), /*with_tests=*/false);
    auto io = mesh_tools_build::add_mesh_io(b.scope("mesh_io"), common, {.with_tests = false, .with_python = true});
    auto proc = mesh_tools_build::add_mesh_proc(b.scope("mesh_proc"), io, {.with_tests = false});
    auto bem = mesh_tools_build::add_mesh_bem(b.scope("mesh_bem"), io, proc, {.with_tests = false, .with_examples = false});
    if (io.py.nanobind)
    {
        mesh_tools_build::add_python_stubs(b, io.py,
                                           {{io.python, "mesh_io", "mesh_io", "mesh_io"},
                                            {proc.python, "mesh_proc", "mesh_proc", "mesh_proc/__init__"},
                                            {proc.python, "mesh_proc", "mesh_proc.generate", "mesh_proc/generate"},
                                            {bem.python, "mesh_bem/_core", "mesh_bem._core", "mesh_bem/_core"}});
    }

    // (after every option is read: options like --gpu=cuda change the output directory)
    const fs::path python_dir = fs::absolute(mesh_tools_build::python_output_dir(b));
    fs::create_directories(b.output_dir().parent_path());
    std::ofstream(b.output_dir().parent_path() / "python_dir.txt") << python_dir.generic_string() << "\n";

    return b.run();
}

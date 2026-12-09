#pragma once

// Reusable nobcpp build definition for mesh_proc (C++ library and tests).
// Include after "nobcpp.hpp" and "mesh_io_build.hpp" and call:
//   auto proc = mesh_tools_build::add_mesh_proc(b.scope("path/to/mesh_proc"), io_targets);

#include <memory>

namespace mesh_tools_build
{

struct MeshProcTargets
{
    std::shared_ptr<nob::Target> core;
    std::shared_ptr<nob::Target> eigen; // header only, public through `core`
    std::shared_ptr<nob::Target> test;
    std::shared_ptr<nob::Target> python; // extension module mesh_proc (null without Python)
};

struct MeshProcOptions
{
    bool with_tests = true;
    bool with_python = true; // needs mesh_io's Python module (the same nanobind)
};

inline MeshProcTargets add_mesh_proc(nob::Scope s, const MeshIoTargets& io, MeshProcOptions opts = {})
{
    nob::Build& b = s.build();
    const bool target_win = nob::target_windows || b.toolchain().msvc_like();

    MeshProcTargets out;

    auto eigen_src = b.fetch("eigen", {.url = "https://gitlab.com/libeigen/eigen/-/archive/5.0.1/eigen-5.0.1.tar.gz"});
    out.eigen = b.header_lib("eigen", eigen_src->dir(), /*system=*/true);

    out.core = s.static_lib("mesh_proc", "src/core");
    out.core->include_dir("src").link(io.core).link(out.eigen);

    if (opts.with_tests)
    {
        out.test = s.executable("mesh_proc_test", "src/test");
        if (target_win && !nob::target_windows)
        {
            out.test->output_name = "mesh_proc_test.exe";
        }
        out.test->link(out.core);
    }

    // Python: functions on mesh_io.Mesh objects; built with mesh_io's nanobind, so the
    // mesh type is shared between the two modules.
    if (opts.with_python && io.py.nanobind)
    {
        out.python = add_python_module(s, io.py, "mesh_proc_python", "mesh_proc", "src/python");
        out.python->link(out.core);
    }
    return out;
}

} // namespace mesh_tools_build

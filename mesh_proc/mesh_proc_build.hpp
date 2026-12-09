#pragma once

// Reusable nobcpp build definition for mesh_proc (C++ library and tests).
// Include after "nobcpp.hpp" and call:
//   auto proc = mesh_tools_build::add_mesh_proc(b.scope("path/to/mesh_proc"), io.core);

#include <memory>

namespace mesh_tools_build
{

struct MeshProcTargets
{
    std::shared_ptr<nob::Target> core;
    std::shared_ptr<nob::Target> eigen; // header only, public through `core`
    std::shared_ptr<nob::Target> test;
};

struct MeshProcOptions
{
    bool with_tests = true;
};

inline MeshProcTargets add_mesh_proc(nob::Scope s, std::shared_ptr<nob::Target> io, MeshProcOptions opts = {})
{
    nob::Build& b = s.build();
    const bool target_win = nob::target_windows || b.toolchain().msvc_like();

    MeshProcTargets out;

    auto eigen_src = b.fetch("eigen", {.url = "https://gitlab.com/libeigen/eigen/-/archive/5.0.1/eigen-5.0.1.tar.gz"});
    out.eigen = b.header_lib("eigen", eigen_src->dir(), /*system=*/true);

    out.core = s.static_lib("mesh_proc", "src/core");
    out.core->include_dir("src").link(io).link(out.eigen);

    if (opts.with_tests)
    {
        out.test = s.executable("mesh_proc_test", "src/test");
        if (target_win && !nob::target_windows)
        {
            out.test->output_name = "mesh_proc_test.exe";
        }
        out.test->link(out.core);
    }
    return out;
}

} // namespace mesh_tools_build

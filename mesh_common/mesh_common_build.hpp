#pragma once

// Reusable nobcpp build definition for mesh_common.
// Include after "nobcpp.hpp" and call add_mesh_common(b.scope("path/to/mesh_common")).

#include <memory>

namespace mesh_tools_build
{

inline std::shared_ptr<nob::Target> add_mesh_common(nob::Scope s, bool with_tests = false)
{
    const bool target_win = nob::target_windows || s.build().toolchain().msvc_like();
    auto common = s.static_lib("mesh_common", "src/core");
    if (!target_win)
    {
        common->link_lib("pthread");
    }
    if (with_tests)
    {
        auto test = s.executable("mesh_common_test", "src/test");
        if (target_win && !nob::target_windows)
        {
            test->output_name = "mesh_common_test.exe";
        }
        test->link(common);
    }
    return common;
}

} // namespace mesh_tools_build

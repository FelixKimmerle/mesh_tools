#pragma once

// Reusable nobcpp build definition for mesh_common.
// Include after "nobcpp.hpp" and call add_mesh_common(b.scope("path/to/mesh_common")).

#include <memory>

namespace mesh_tools_build
{

inline std::shared_ptr<nob::Target> add_mesh_common(nob::Scope s, bool with_tests = false)
{
    auto common = s.static_lib("mesh_common", "src/core");
    if (!nob::target_windows)
    {
        common->link_lib("pthread");
    }
    if (with_tests)
    {
        s.executable("mesh_common_test", "src/test")->link(common);
    }
    return common;
}

} // namespace mesh_tools_build

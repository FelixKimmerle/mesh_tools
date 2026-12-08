#pragma once

#include <functional>
#include <string_view>

namespace mesh_tools::proc
{

// Optional progress callback of long operations: a short stage name and the
// fraction [0, 1] of the whole operation that is done. May be called from the
// worker thread running the operation; keep it cheap and thread-safe.
using ProgressFn = std::function<void(std::string_view stage, float fraction)>;

inline void report(const ProgressFn& progress, std::string_view stage, float fraction)
{
    if (progress)
    {
        progress(stage, fraction);
    }
}

} // namespace mesh_tools::proc

#pragma once

#include "mesh.hpp"

#include <cstdint>
#include <span>
#include <vector>

namespace mesh_tools::proc
{

// Builds a new field whose i-th tuple is tuple `indices[i]` of `field`
// (all num_components values of it). Works for every DataVariant type.
inline Field gather_field(const Field& field, std::span<const uint64_t> indices)
{
    Field out;
    out.name = field.name;
    out.num_components = field.num_components;
    out.data = std::visit(
        [&](const auto& src) -> DataVariant {
            using T = typename std::decay_t<decltype(src)>::value_type;
            const size_t nc = field.num_components;
            std::vector<T> dst;
            dst.reserve(indices.size() * nc);
            for (uint64_t i : indices)
            {
                dst.insert(dst.end(), src.begin() + i * nc, src.begin() + (i + 1) * nc);
            }
            return dst;
        },
        field.data);
    return out;
}

} // namespace mesh_tools::proc

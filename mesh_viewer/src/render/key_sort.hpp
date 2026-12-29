#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace mesh_tools::viewer
{

struct KeyIndex
{
    uint32_t key, index;
};

// Sorts by the lowest `bits` bits of the keys, small ones first; equal ones keep their order (radix sort,
// `digit_bits` at a time). `scratch`: memory it needs, so that sorting again and again allocates nothing.
template <int bits, int digit_bits> void sort_by_key(std::vector<KeyIndex>& entries, std::vector<KeyIndex>& scratch)
{
    static_assert(bits % digit_bits == 0);
    constexpr uint32_t mask = (1u << digit_bits) - 1u;
    scratch.resize(entries.size());
    for (int shift = 0; shift < bits; shift += digit_bits)
    {
        std::array<uint32_t, size_t(mask) + 2> start{};
        for (const KeyIndex& e : entries)
        {
            ++start[((e.key >> shift) & mask) + 1];
        }
        for (size_t i = 1; i < start.size(); ++i)
        {
            start[i] += start[i - 1];
        }
        for (const KeyIndex& e : entries)
        {
            scratch[start[(e.key >> shift) & mask]++] = e;
        }
        entries.swap(scratch);
    }
}

} // namespace mesh_tools::viewer

#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <exception>
#include <mutex>
#include <thread>
#include <vector>

// Minimal data parallelism for the mesh libraries: split an index range into
// one contiguous chunk per worker thread. No pool, no dependencies; threads are
// started per call, which costs a few tens of microseconds, so small ranges
// (< min_chunk per thread) simply run on the calling thread.
namespace mesh_tools::parallel
{

namespace detail
{
inline std::atomic<unsigned>& thread_count_override()
{
    static std::atomic<unsigned> value{0};
    return value;
}
} // namespace detail

// Number of worker threads used (hardware threads unless overridden).
inline unsigned thread_count()
{
    const unsigned forced = detail::thread_count_override().load(std::memory_order_relaxed);
    if (forced > 0)
    {
        return forced;
    }
    const unsigned hw = std::thread::hardware_concurrency();
    return hw > 0 ? hw : 1;
}

// 0 restores the default (all hardware threads); 1 makes everything serial.
inline void set_thread_count(unsigned count)
{
    detail::thread_count_override().store(count, std::memory_order_relaxed);
}

// Calls fn(chunk_begin, chunk_end, chunk_index) for contiguous chunks covering
// [0, n), in parallel. Returns the number of chunks used. The first exception
// thrown by any chunk is rethrown after all chunks finished.
template <typename Fn> size_t for_chunks(size_t n, Fn&& fn, size_t min_chunk = 4096)
{
    if (n == 0)
    {
        return 0;
    }
    const size_t max_chunks = std::max<size_t>(1, n / std::max<size_t>(min_chunk, 1));
    const size_t chunks = std::min<size_t>(thread_count(), max_chunks);
    if (chunks <= 1)
    {
        fn(size_t(0), n, size_t(0));
        return 1;
    }

    std::exception_ptr error;
    std::mutex error_mutex;
    const size_t base = n / chunks;
    const size_t rem = n % chunks;
    auto run = [&](size_t c) {
        const size_t begin = base * c + std::min(c, rem);
        const size_t end = begin + base + (c < rem ? 1 : 0);
        try
        {
            fn(begin, end, c);
        }
        catch (...)
        {
            std::lock_guard lock(error_mutex);
            if (!error)
            {
                error = std::current_exception();
            }
        }
    };
    {
        std::vector<std::jthread> workers;
        workers.reserve(chunks - 1);
        for (size_t c = 1; c < chunks; ++c)
        {
            workers.emplace_back(run, c);
        }
        run(0);
    }
    if (error)
    {
        std::rethrow_exception(error);
    }
    return chunks;
}

// Calls fn(i) for every i in [0, n), in parallel.
template <typename Fn> void for_each_index(size_t n, Fn&& fn, size_t min_chunk = 4096)
{
    for_chunks(
        n,
        [&](size_t begin, size_t end, size_t) {
            for (size_t i = begin; i < end; ++i)
            {
                fn(i);
            }
        },
        min_chunk);
}

// Runs the given callables concurrently (respecting thread_count()) and waits for all of them.
template <typename First, typename... Rest> void invoke(First&& first, Rest&&... rest)
{
    if constexpr (sizeof...(Rest) == 0)
    {
        first();
        return;
    }
    if (thread_count() <= 1)
    {
        first();
        (rest(), ...);
        return;
    }
    std::exception_ptr error;
    std::mutex error_mutex;
    auto guarded = [&](auto& f) {
        try
        {
            f();
        }
        catch (...)
        {
            std::lock_guard lock(error_mutex);
            if (!error)
            {
                error = std::current_exception();
            }
        }
    };
    {
        std::vector<std::jthread> workers;
        workers.reserve(sizeof...(Rest));
        (workers.emplace_back([&] { guarded(rest); }), ...);
        guarded(first);
    }
    if (error)
    {
        std::rethrow_exception(error);
    }
}

} // namespace mesh_tools::parallel

#include "log/log.hpp"
#include "log/sinks.hpp"
#include "parallel/parallel.hpp"

#include <atomic>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <thread>

using namespace mesh_tools;

namespace
{

int g_failures = 0;

void check(bool condition, const char* what)
{
    if (!condition)
    {
        ++g_failures;
        std::cerr << "  [FAIL] " << what << "\n";
    }
}

constexpr logging::Channel test_log{"test"};

} // namespace

int main()
{
    auto ring = std::make_shared<logging::RingBufferSink>(3);
    logging::Logger::instance().add_sink(ring);

    // Formatting, channels and source locations.
    logging::info("hello {}", 42);
    test_log.warning("value {} out of range [{}, {}]", 7, 0, 5);
    {
        const auto records = ring->snapshot();
        check(records.size() == 2, "two records captured");
        check(records[0].message == "hello 42", "formatted message");
        check(records[0].channel == "app", "default channel");
        check(records[1].channel == "test", "named channel");
        check(records[1].level == logging::Level::Warning, "level");
        check(logging::short_file_name(records[1].location) == "main.cpp", "source location captured");
    }

    // Capacity: only the newest records are kept.
    for (int i = 0; i < 5; ++i)
    {
        logging::info("n {}", i);
    }
    {
        const auto records = ring->snapshot();
        check(records.size() == 3, "ring buffer capacity");
        check(records.back().message == "n 4", "ring buffer keeps newest");
    }

    // Level filter.
    logging::Logger::instance().set_min_level(logging::Level::Warning);
    const auto rev = ring->revision();
    logging::info("dropped");
    check(ring->revision() == rev, "records below min level are dropped");
    logging::Logger::instance().set_min_level(logging::Level::Debug);

    // File sink.
    const auto path = std::filesystem::path(PROJECT_ROOT_DIR) / "tmp" / "mesh_common_test" / "test.log";
    std::filesystem::remove(path);
    {
        auto file = std::make_shared<logging::FileSink>(path);
        check(file->is_open(), "file sink opens");
        logging::Logger::instance().add_sink(file);
        logging::error("written to file");
        logging::Logger::instance().remove_sink(file);
    }
    std::ifstream in(path);
    std::stringstream content;
    content << in.rdbuf();
    check(content.str().find("written to file") != std::string::npos, "file sink content");
    check(content.str().find("error") != std::string::npos, "file sink level");

    // Concurrent logging must not crash or lose records.
    auto big = std::make_shared<logging::RingBufferSink>(10000);
    logging::Logger::instance().clear_sinks(); // keep the terminal quiet
    logging::Logger::instance().add_sink(big);
    std::vector<std::thread> threads;
    for (int t = 0; t < 4; ++t)
    {
        threads.emplace_back([t] {
            for (int i = 0; i < 250; ++i)
            {
                logging::debug("thread {} message {}", t, i);
            }
        });
    }
    for (auto& t : threads)
    {
        t.join();
    }
    check(big->snapshot().size() == 1000, "thread-safe logging");

    // RingBufferSink clear + null sink guard.
    big->clear();
    check(big->snapshot().empty(), "ring buffer clear");
    logging::Logger::instance().add_sink(nullptr);
    logging::info("ignored null sink");
    check(big->snapshot().size() == 1, "null sink ignored safely");

    // Parallel primitives: for_chunks, for_each_index, invoke, serial override, exception propagation.
    {
        check(parallel::for_chunks(0, [](size_t, size_t, size_t) {}) == 0, "for_chunks(0)");

        std::vector<int> vals(20000, 0);
        parallel::for_each_index(vals.size(), [&](size_t i) { vals[i] = static_cast<int>(i); }, 512);
        bool seq_ok = true;
        for (size_t i = 0; i < vals.size(); ++i)
        {
            if (vals[i] != static_cast<int>(i))
            {
                seq_ok = false;
                break;
            }
        }
        check(seq_ok, "for_each_index writes all indices");

        std::atomic<int> a{0}, b{0}, c{0};
        parallel::invoke([&] { a = 1; }, [&] { b = 2; }, [&] { c = 3; });
        check(a == 1 && b == 2 && c == 3, "invoke runs all callables");

        parallel::set_thread_count(1);
        check(parallel::for_chunks(10000, [](size_t, size_t, size_t) {}, 128) == 1, "set_thread_count(1)");
        a = 0;
        b = 0;
        parallel::invoke([&] { a = 10; }, [&] { b = 20; });
        check(a == 10 && b == 20, "invoke respects set_thread_count(1)");
        parallel::set_thread_count(0);

        bool caught = false;
        try
        {
            parallel::for_each_index(
                10000,
                [](size_t i) {
                    if (i == 7777)
                    {
                        throw std::runtime_error("worker boom");
                    }
                },
                512);
        }
        catch (const std::runtime_error&)
        {
            caught = true;
        }
        check(caught, "for_each_index rethrows worker exception");
    }

    std::cout << (g_failures == 0 ? "All mesh_common tests passed.\n" : "mesh_common tests FAILED.\n");
    return g_failures == 0 ? 0 : 1;
}

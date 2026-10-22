#include "log/log.hpp"
#include "log/sinks.hpp"

#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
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
        logging::info("n {}", i);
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
        threads.emplace_back([t] {
            for (int i = 0; i < 250; ++i)
                logging::debug("thread {} message {}", t, i);
        });
    for (auto& t : threads)
        t.join();
    check(big->snapshot().size() == 1000, "thread-safe logging");

    std::cout << (g_failures == 0 ? "All logging tests passed.\n" : "Logging tests FAILED.\n");
    return g_failures == 0 ? 0 : 1;
}

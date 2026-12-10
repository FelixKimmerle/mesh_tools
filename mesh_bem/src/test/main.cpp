#include "test.hpp"

#include <chrono>
#include <cstring>

// mesh_bem_test [--quick] [name filter]   --quick: without SLOW_TEST cases (CI runners)
int main(int argc, char** argv)
{
    bool quick = false;
    const char* filter = nullptr;
    for (int i = 1; i < argc; ++i)
    {
        if (std::strcmp(argv[i], "--quick") == 0)
        {
            quick = true;
        }
        else
        {
            filter = argv[i];
        }
    }
    int run = 0, skipped = 0;
    for (auto& c : t::registry())
    {
        if (filter && !std::strstr(c.name, filter))
        {
            continue;
        }
        if (quick && c.slow)
        {
            ++skipped;
            continue;
        }
        const int before = t::failures();
        const auto t0 = std::chrono::steady_clock::now();
        try
        {
            c.fn();
        }
        catch (const std::exception& e)
        {
            std::printf("  EXCEPTION: %s\n", e.what());
            ++t::failures();
        }
        const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        std::printf("%-6s %-40s %8.3fs\n", t::failures() == before ? "ok" : "FAIL", c.name, s);
        ++run;
    }
    std::printf("%d tests (%d slow ones skipped), %d failed checks\n", run, skipped, t::failures());
    return t::failures() ? 1 : 0;
}

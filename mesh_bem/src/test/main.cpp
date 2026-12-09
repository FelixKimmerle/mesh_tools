#include "test.hpp"

#include <chrono>
#include <cstring>

int main(int argc, char** argv)
{
    int run = 0;
    for (auto& c : t::registry())
    {
        if (argc > 1 && !std::strstr(c.name, argv[1]))
        {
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
    std::printf("%d tests, %d failed checks\n", run, t::failures());
    return t::failures() ? 1 : 0;
}

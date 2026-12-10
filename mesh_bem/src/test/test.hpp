#pragma once
// Minimal test registry: TEST(name) { CHECK(...); CHECK_NEAR(a, b, tol); }
// SLOW_TEST(name): seconds of CPU (full solves); skipped by `mesh_bem_test --quick` (CI).
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

namespace t
{
struct Case
{
    const char* name;
    std::function<void()> fn;
    bool slow = false;
};
inline std::vector<Case>& registry()
{
    static std::vector<Case> r;
    return r;
}
inline int& failures()
{
    static int f = 0;
    return f;
}
struct Reg
{
    Reg(const char* n, std::function<void()> f, bool slow = false)
    {
        registry().push_back({n, std::move(f), slow});
    }
};
} // namespace t

#define TEST(name)                                                                                                     \
    static void test_##name();                                                                                         \
    static t::Reg reg_##name(#name, test_##name);                                                                      \
    static void test_##name()

#define SLOW_TEST(name)                                                                                                \
    static void test_##name();                                                                                         \
    static t::Reg reg_##name(#name, test_##name, /*slow=*/true);                                                       \
    static void test_##name()

#define CHECK(cond)                                                                                                    \
    do                                                                                                                 \
    {                                                                                                                  \
        if (!(cond))                                                                                                   \
        {                                                                                                              \
            std::printf("  FAILED %s:%d: %s\n", __FILE__, __LINE__, #cond);                                            \
            ++t::failures();                                                                                           \
        }                                                                                                              \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                                                          \
    do                                                                                                                 \
    {                                                                                                                  \
        const double va_ = (a), vb_ = (b);                                                                             \
        if (!(std::abs(va_ - vb_) <= (tol)))                                                                           \
        {                                                                                                              \
            std::printf("  FAILED %s:%d: %s = %.15g vs %s = %.15g (tol %g, diff %.3g)\n", __FILE__, __LINE__, #a, va_, \
                        #b, vb_, double(tol), std::abs(va_ - vb_));                                                    \
            ++t::failures();                                                                                           \
        }                                                                                                              \
    } while (0)

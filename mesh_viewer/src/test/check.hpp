#pragma once

#include <iostream>
#include <string>

inline int g_failures = 0;

inline void check(bool condition, const std::string& what)
{
    if (!condition)
    {
        std::cerr << "FAILED: " << what << "\n";
        ++g_failures;
    }
}

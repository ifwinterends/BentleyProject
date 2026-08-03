#pragma once

#include <cmath>
#include <cstdio>

namespace tests
{

inline bool NearlyEqual(double a, double b, double eps = 1e-6)
{
    return std::fabs(a - b) < eps;
}

// Prints PASS/FAIL for a single named check and returns 1 if it failed, 0 if
// it passed, so callers can accumulate a running failure count with
// `failures += Check(...)`.
inline int Check(const char* name, bool ok, const char* detail = "")
{
    std::printf("[%s] %s %s\n", name, ok ? "PASS" : "FAIL", detail);
    return ok ? 0 : 1;
}

}  // namespace tests

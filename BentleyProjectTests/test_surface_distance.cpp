#include "test_surface_distance.h"

#include "surface.h"
#include "test_util.h"

#include <cmath>
#include <cstdio>

using terrain::HeightFn;
using terrain::surfaceDistance;

namespace tests
{

namespace
{

int CheckDistance(const char* name, double got, double expected, double eps = 1e-6)
{
    bool ok = NearlyEqual(got, expected, eps);
    std::printf("[%s] %s got=%.9f expected=%.9f\n", name, ok ? "PASS" : "FAIL", got, expected);
    return ok ? 0 : 1;
}

}  // namespace

int RunSurfaceDistanceTests()
{
    int failures = 0;

    // Flat terrain: surface distance must equal horizontalScale * 2D pixel
    // distance, regardless of A/B or the constant height.
    {
        HeightFn flat = [](int, int)
        {
            return 123.4;
        };
        double ax = 2.3, ay = 5.1, bx = 400.7, by = 88.2;
        double got = surfaceDistance({ax, ay}, {bx, by}, 512, 512, flat, 30.0);
        double expected = 30.0 * std::sqrt((bx - ax) * (bx - ax) + (by - ay) * (by - ay));
        failures += CheckDistance("flat-region", got, expected);
    }

    // A == B -> 0, regardless of terrain.
    {
        HeightFn bumpy = [](int x, int y)
        {
            return static_cast<double>((x * 37 + y * 13) % 50);
        };
        failures += CheckDistance("a-equals-b", surfaceDistance({9.4, 2.1}, {9.4, 2.1}, 512, 512, bumpy, 30.0),
                                   0.0);
    }

    // Hand-computed single-cell diagonal crossing. Cell (0,0):
    // TL=(0,0,0), TR=(1,0,0), BL=(0,1,0), BR=(1,1,10). Path (0.2,0.2)->(0.8,0.8)
    // crosses the diagonal x+y=1 at t=0.5, i.e. world point (0.5,0.5,0).
    // Segment 1: (0.2,0.2,0)->(0.5,0.5,0), length sqrt(0.3^2+0.3^2) = sqrt(0.18).
    // Segment 2: (0.5,0.5,0)->(0.8,0.8,6.0) [z=6.0 via barycentric on TR,BR,BL],
    // length sqrt(0.3^2+0.3^2+6.0^2) = sqrt(36.18).
    {
        HeightFn bump = [](int x, int y)
        {
            return (x == 1 && y == 1) ? 10.0 : 0.0;
        };
        double got = surfaceDistance({0.2, 0.2}, {0.8, 0.8}, 512, 512, bump, 1.0);
        double expected = std::sqrt(0.18) + std::sqrt(36.18);
        failures += CheckDistance("single-cell-diagonal-slope", got, expected);
    }

    // Symmetry across a multi-cell path on non-trivial terrain.
    {
        HeightFn terrain = [](int x, int y)
        {
            return static_cast<double>((x * 7 + y * 11 + (x * y) % 5) % 40);
        };
        double d1 = surfaceDistance({0.3, 4.7}, {6.6, 1.1}, 512, 512, terrain, 30.0);
        double d2 = surfaceDistance({6.6, 1.1}, {0.3, 4.7}, 512, 512, terrain, 30.0);
        failures += CheckDistance("symmetry", d1, d2, 1e-6);
    }

    // Surface distance must be >= the flat 2D distance scaled by
    // horizontalScale (the path can only detour along the surface, never
    // shortcut through it).
    {
        HeightFn terrain = [](int x, int y)
        {
            return static_cast<double>((x * 3 + y * 17) % 60);
        };
        double ax = 1.5, ay = 1.5, bx = 8.5, by = 6.5;
        double got = surfaceDistance({ax, ay}, {bx, by}, 512, 512, terrain, 30.0);
        double flatMin = 30.0 * std::sqrt((bx - ax) * (bx - ax) + (by - ay) * (by - ay));
        bool ok = got >= flatMin - 1e-6;
        std::printf("[surface->=flat] %s got=%.6f flatMin=%.6f\n", ok ? "PASS" : "FAIL", got, flatMin);
        if (!ok) ++failures;
    }

    return failures;
}

}  // namespace tests

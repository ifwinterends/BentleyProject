#include "test_height.h"

#include "surface.h"
#include "test_util.h"

#include <cstdio>

using terrain::cellHeightAt;
using terrain::planeZ;

namespace tests
{

namespace
{

int CheckHeight(const char* name, double got, double expected)
{
    bool ok = NearlyEqual(got, expected, 1e-9);
    std::printf("[%s] %s got=%.9f expected=%.9f\n", name, ok ? "PASS" : "FAIL", got, expected);
    return ok ? 0 : 1;
}

}  // namespace

int RunHeightInterpolationTests()
{
    int failures = 0;

    // planeZ: simple right triangle (0,0,0),(1,0,0),(0,1,2). Midpoint of the
    // z=0->2 edge (0,0.5) should be 1.0.
    failures += CheckHeight("planeZ-edge-midpoint", planeZ({0, 0, 0}, {1, 0, 0}, {0, 1, 2}, {0, 0.5}), 1.0);
    // Centroid should be the average of the three vertex heights.
    failures += CheckHeight("planeZ-centroid",
                             planeZ({0, 0, 0}, {1, 0, 0}, {0, 1, 2}, {1.0 / 3, 1.0 / 3}), 2.0 / 3);
    // Extrapolation outside the triangle is still exact for a true plane:
    // z = 2*y here (independent of x), so (5, 0.25) -> 0.5.
    failures += CheckHeight("planeZ-extrapolate", planeZ({0, 0, 0}, {1, 0, 0}, {0, 1, 2}, {5, 0.25}), 0.5);

    // cellHeightAt: flat heightmap, every vertex = 7.
    {
        auto flat = [](int, int)
        {
            return 7.0;
        };
        failures += CheckHeight("flat-interior", cellHeightAt({3.7, 4.2}, 10, 10, flat), 7.0);
        failures += CheckHeight("flat-on-diagonal", cellHeightAt({3.5, 4.5}, 10, 10, flat), 7.0);
        failures += CheckHeight("flat-at-vertex", cellHeightAt({4.0, 4.0}, 10, 10, flat), 7.0);
    }

    // cellHeightAt: height = 2*x (linear in x only), grid 10x10. Every plane
    // in the mesh reproduces a globally-linear function exactly.
    {
        auto rampX = [](int x, int)
        {
            return 2.0 * x;
        };
        failures += CheckHeight("ramp-x-interior", cellHeightAt({3.7, 4.2}, 10, 10, rampX), 7.4);
        failures += CheckHeight("ramp-x-diagonal", cellHeightAt({3.5, 4.5}, 10, 10, rampX), 7.0);
    }

    // cellHeightAt: single "bump" at one grid vertex, rest flat 0.
    // Cell (0,0): TL=(0,0)=0, TR=(1,0)=0, BL=(0,1)=0, BR=(1,1)=10.
    // Upper triangle (TL,TR,BL) is entirely flat 0 (bump not in it).
    // Lower triangle (TR,BR,BL) interpolates between 0,10,0.
    {
        auto bump = [](int x, int y)
        {
            return (x == 1 && y == 1) ? 10.0 : 0.0;
        };
        // In the upper (TL) triangle: local (0.2, 0.2), u+v=0.4 <= 1.
        failures += CheckHeight("bump-upper-triangle", cellHeightAt({0.2, 0.2}, 10, 10, bump), 0.0);
        // In the lower (BR) triangle: local (0.8, 0.8), u+v=1.6 > 1. Cross-check
        // against planeZ directly on triangle TR=(1,0,0), BR=(1,1,10), BL=(0,1,0).
        double expected = planeZ({1, 0, 0}, {1, 1, 10}, {0, 1, 0}, {0.8, 0.8});
        failures += CheckHeight("bump-lower-triangle", cellHeightAt({0.8, 0.8}, 10, 10, bump), expected);
        // Continuity across the shared diagonal edge (TR-BL, u+v=1): a point
        // on the diagonal (local 0.5,0.5) must agree from both sides. Since
        // TR=0 and BL=0, the shared edge is flat 0 regardless of BR's bump.
        failures += CheckHeight("bump-diagonal-continuity", cellHeightAt({0.5, 0.5}, 10, 10, bump), 0.0);
    }

    // Boundary clamp: point exactly on the last vertex (gridWidth-1) must
    // not read out of bounds and must equal that vertex's own height.
    {
        auto vertexId = [](int x, int y)
        {
            return static_cast<double>(x * 100 + y);
        };
        failures += CheckHeight("boundary-clamp", cellHeightAt({9.0, 9.0}, 10, 10, vertexId), 909.0);
    }

    return failures;
}

}  // namespace tests

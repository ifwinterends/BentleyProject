#include "test_crossings.h"
#include "test_height.h"
#include "test_heightmap.h"
#include "test_surface_distance.h"

#include <cstdio>

int main()
{
    int failures = 0;

    std::printf("--- findCrossings ---\n");
    failures += tests::RunFindCrossingsTests();

    std::printf("\n--- planeZ / cellHeightAt ---\n");
    failures += tests::RunHeightInterpolationTests();

    std::printf("\n--- surfaceDistance ---\n");
    failures += tests::RunSurfaceDistanceTests();

    std::printf("\n--- HeightMap ---\n");
    failures += tests::RunHeightMapTests();

    std::printf("\n%s: %d failing check(s)\n", failures == 0 ? "ALL TESTS PASSED" : "TESTS FAILED", failures);
    return failures == 0 ? 0 : 1;
}

#include <cstdio>
#include <cstdlib>
#include <exception>

#include "src/heightmap.h"
#include "src/surface.h"

using terrain::HeightMap;
using terrain::surfaceDistance;

namespace
{

void printUsage(const char* exeName)
{
    std::fprintf(stderr,
                 "Usage: %s <pre.data> <post.data> [ax ay bx by]\n"
                 "  pre.data, post.data  Raw %dx%d heightmap files.\n"
                 "  ax ay bx by          Pixel coordinates of path endpoints A and B,\n"
                 "                       each in [0,%d]. Defaults to opposite corners:\n"
                 "                       (0,0) -> (%d,%d).\n",
                 exeName, HeightMap::kWidth, HeightMap::kHeight, HeightMap::kWidth - 1,
                 HeightMap::kWidth - 1, HeightMap::kHeight - 1);
}

bool inBounds(double v, int maxIndex)
{
    return v >= 0.0 && v <= static_cast<double>(maxIndex);
}

}  // namespace

int main(int argc, char* argv[])
{
    if (argc != 3 && argc != 7)
    {
        printUsage(argv[0]);
        return 1;
    }

    double ax = 0.0;
    double ay = 0.0;
    double bx = HeightMap::kWidth - 1;
    double by = HeightMap::kHeight - 1;
    if (argc == 7)
    {
        ax = std::atof(argv[3]);
        ay = std::atof(argv[4]);
        bx = std::atof(argv[5]);
        by = std::atof(argv[6]);
    }

    if (!inBounds(ax, HeightMap::kWidth - 1) || !inBounds(bx, HeightMap::kWidth - 1) ||
        !inBounds(ay, HeightMap::kHeight - 1) || !inBounds(by, HeightMap::kHeight - 1))
    {
        std::fprintf(stderr, "Error: A/B must be within [0,%d]x[0,%d] pixel coordinates.\n",
                     HeightMap::kWidth - 1, HeightMap::kHeight - 1);
        return 1;
    }

    HeightMap pre;
    HeightMap post;
    double preDist = 0.0;
    double postDist = 0.0;
    try
    {
        pre = HeightMap::load(argv[1]);
        post = HeightMap::load(argv[2]);

        auto preHeightFn = [&pre](int x, int y)
        {
            return pre.heightMeters(x, y);
        };
        auto postHeightFn = [&post](int x, int y)
        {
            return post.heightMeters(x, y);
        };

        preDist = surfaceDistance({ax, ay}, {bx, by}, HeightMap::kWidth, HeightMap::kHeight,
                                   preHeightFn, HeightMap::kHorizontalScaleMeters);
        postDist = surfaceDistance({ax, ay}, {bx, by}, HeightMap::kWidth, HeightMap::kHeight,
                                    postHeightFn, HeightMap::kHorizontalScaleMeters);
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "Error: %s\n", e.what());
        return 1;
    }

    std::printf("Path: (%.2f, %.2f) -> (%.2f, %.2f)\n", ax, ay, bx, by);
    std::printf("Pre-eruption surface distance:  %.3f m\n", preDist);
    std::printf("Post-eruption surface distance: %.3f m\n", postDist);
    std::printf("Difference (post - pre):        %.3f m\n", postDist - preDist);

    return 0;
}

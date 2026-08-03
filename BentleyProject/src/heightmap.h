#pragma once

#include "surface.h"

#include <cstdint>
#include <string>
#include <vector>

namespace terrain
{

class HeightMap
{
public:
    static constexpr int kWidth = 512;
    static constexpr int kHeight = 512;
    static constexpr double kHorizontalScaleMeters = 30.0;
    static constexpr double kVerticalScaleMeters = 11.0;

    // Loads a raw, row-major, top-left-origin, 1-byte-per-pixel .data file
    // of exactly kWidth*kHeight bytes. Throws std::runtime_error if the file
    // can't be opened or isn't exactly that size.
    static HeightMap load(const std::string& path);

    // Height in meters at integer grid vertex (x, y). Caller must pass
    // in-bounds coordinates: 0 <= x < kWidth, 0 <= y < kHeight.
    double heightMeters(int x, int y) const;

    int width() const
    {
        return kWidth;
    }

    int height() const
    {
        return kHeight;
    }

private:
    std::vector<std::uint8_t> data_;
};

// Surface distance (in meters) between two pixel-space points on this
// heightmap, per the assignment's suggested API -- callers just supply the
// heightmap and the two points; this derives gridWidth/gridHeight/
// horizontalScaleMeters from the heightmap itself instead of making the
// caller pass them. Delegates to the generic surfaceDistance() in
// surface.h, which stays heightmap-agnostic so it can also be exercised
// directly against synthetic terrain in tests.
double surfaceDistance(const HeightMap& heightMap, Point2 a, Point2 b);

}  // namespace terrain

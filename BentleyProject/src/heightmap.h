#pragma once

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

}  // namespace terrain

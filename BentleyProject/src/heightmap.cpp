#include "heightmap.h"

#include <fstream>
#include <stdexcept>

namespace terrain
{

HeightMap HeightMap::load(const std::string& path)
{
    std::ifstream file(path, std::ios::binary);
    if (!file)
    {
        throw std::runtime_error("Could not open heightmap file: " + path);
    }

    HeightMap hm;
    hm.data_.resize(static_cast<size_t>(kWidth) * static_cast<size_t>(kHeight));
    file.read(reinterpret_cast<char*>(hm.data_.data()), static_cast<std::streamsize>(hm.data_.size()));
    if (!file || file.gcount() != static_cast<std::streamsize>(hm.data_.size()))
    {
        throw std::runtime_error("Heightmap file is not exactly " + std::to_string(kWidth) + "x" +
                                  std::to_string(kHeight) + " bytes: " + path);
    }

    // Reads that succeeded but left extra trailing bytes indicate the wrong
    // file (e.g. the .png was passed instead of the .data).
    file.peek();
    if (!file.eof())
    {
        throw std::runtime_error("Heightmap file is larger than " + std::to_string(kWidth) + "x" +
                                  std::to_string(kHeight) + " bytes: " + path);
    }

    return hm;
}

double HeightMap::heightMeters(int x, int y) const
{
    const size_t index = static_cast<size_t>(y) * static_cast<size_t>(kWidth) + static_cast<size_t>(x);
    return kVerticalScaleMeters * static_cast<double>(data_[index]);
}

double surfaceDistance(const HeightMap& heightMap, Point2 a, Point2 b)
{
    auto heightAt = [&heightMap](int x, int y)
    {
        return heightMap.heightMeters(x, y);
    };
    return surfaceDistance(a, b, heightMap.width(), heightMap.height(), heightAt,
                            HeightMap::kHorizontalScaleMeters);
}

}  // namespace terrain

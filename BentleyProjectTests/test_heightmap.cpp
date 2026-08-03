#include "test_heightmap.h"

#include "heightmap.h"
#include "test_util.h"

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <vector>

using terrain::HeightMap;

namespace tests
{

namespace
{

void WriteFile(const std::filesystem::path& path, const std::vector<std::uint8_t>& bytes)
{
    std::ofstream f(path, std::ios::binary);
    f.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
}

bool Throws(const std::filesystem::path& path)
{
    try
    {
        HeightMap::load(path.string());
    }
    catch (const std::runtime_error&)
    {
        return true;
    }
    return false;
}

}  // namespace

int RunHeightMapTests()
{
    int failures = 0;

    const std::filesystem::path dir =
        std::filesystem::temp_directory_path() / "bentley_project_heightmap_tests";
    std::filesystem::create_directories(dir);

    // Correctly-sized synthetic file: value = (x + y) % 256 at each pixel.
    {
        std::vector<std::uint8_t> bytes(static_cast<size_t>(HeightMap::kWidth) * HeightMap::kHeight);
        for (int y = 0; y < HeightMap::kHeight; ++y)
        {
            for (int x = 0; x < HeightMap::kWidth; ++x)
            {
                bytes[static_cast<size_t>(y) * HeightMap::kWidth + x] = static_cast<std::uint8_t>((x + y) % 256);
            }
        }
        const std::filesystem::path path = dir / "good.data";
        WriteFile(path, bytes);

        HeightMap hm = HeightMap::load(path.string());
        failures += Check("load-good-file", true);
        failures += Check("height-origin", hm.heightMeters(0, 0) == 11.0 * 0.0);
        failures += Check("height-5-7", hm.heightMeters(5, 7) == 11.0 * 12.0);
        failures += Check("height-wrap", hm.heightMeters(200, 100) == 11.0 * ((200 + 100) % 256));
    }

    // Wrong size (too small): must throw.
    {
        const std::filesystem::path path = dir / "small.data";
        WriteFile(path, std::vector<std::uint8_t>(100, 42));
        failures += Check("reject-undersized-file", Throws(path));
    }

    // Wrong size (too large): must throw.
    {
        const std::filesystem::path path = dir / "large.data";
        WriteFile(path, std::vector<std::uint8_t>(static_cast<size_t>(HeightMap::kWidth) * HeightMap::kHeight + 500,
                                                    1));
        failures += Check("reject-oversized-file", Throws(path));
    }

    // Nonexistent file: must throw.
    failures += Check("reject-missing-file", Throws(dir / "does_not_exist.data"));

    std::filesystem::remove_all(dir);

    return failures;
}

}  // namespace tests

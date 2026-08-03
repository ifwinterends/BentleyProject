#pragma once

namespace tests
{

// Runs HeightMap::load()/heightMeters() checks; prints PASS/FAIL per case
// and returns the number of failing checks (0 = all passed). Writes and
// cleans up small synthetic .data files under the system temp directory.
int RunHeightMapTests();

}  // namespace tests

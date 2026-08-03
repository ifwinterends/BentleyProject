# Terrain Surface Distance

Computes the surface distance of a straight-line path (in pixel space) across a
512x512 heightmap, treating the terrain as a triangulated grid (not a
bilinear/flat approximation of each cell). Runs the same path against the
Mount St. Helens pre- and post-eruption heightmaps and prints the difference.

## How it works

- Each heightmap sample is a grid vertex. Each 1x1 cell between four adjacent
  vertices is split into two triangles along the diagonal that runs
  bottom-left to top-right (matching the reference diagram in the prompt),
  i.e. the diagonal line `x + y = constant` within each cell.
- A path from A to B is a straight line in 2D pixel space. Its surface length
  is the sum of the 3D lengths of the pieces where it crosses each triangle:
  the path is walked cell-by-cell, and every point where it crosses a grid
  line or a cell diagonal is found (`src/surface.cpp: findCrossings`).
- At each crossing, height is interpolated on the plane of the triangle it's
  on (barycentric, not bilinear) (`src/surface.cpp: cellHeightAt`/`planeZ`).
  Because a triangle's height field is a true plane, each straight 2D piece
  maps to an exactly straight 3D segment, so per-piece length is exact
  Euclidean distance, not an approximation.
- `surfaceDistance()` sums those piece lengths after scaling pixel coordinates
  by the 30 m/pixel horizontal resolution; heights are already in meters
  (`HeightMap::heightMeters` applies the 11 m/height-unit vertical scale).
- Two overloads: `surfaceDistance(const HeightMap&, Point2 a, Point2 b)`
  (`src/heightmap.h/.cpp`) is the top-level API -- just a heightmap and the
  two points, as the assignment describes. It delegates to the generic
  `surfaceDistance(Point2 a, Point2 b, gridWidth, gridHeight, heightAt,
  horizontalScaleMeters)` (`src/surface.h/.cpp`), which stays
  heightmap-agnostic so it can be exercised directly against synthetic
  terrain in tests.

## Project layout

```
BentleyProject.sln
BentleyProject/                        # Main app
  BentleyProject.cpp                   # CLI entry point (main)
  src/heightmap.h/.cpp                 # Loads a .data file, exposes height in meters
  src/surface.h/.cpp                   # Crossing walk, triangle plane interpolation, surfaceDistance()
BentleyProjectTests/                   # Unit tests (see Testing below)
  main.cpp, test_*.cpp                 # Test runner + one file per source module
```

## Building

**Visual Studio**: open `BentleyProject.sln` and build (Debug or Release,
x64). The solution has two projects, both C++17: `BentleyProject` (the CLI)
and `BentleyProjectTests` (unit tests) -- building the solution builds both.

**Command line** (from a Developer Command Prompt / after running
`vcvarsall.bat x64`):

```
msbuild BentleyProject.sln /p:Configuration=Release /p:Platform=x64
```

Executables are produced at `x64\Release\BentleyProject.exe` and
`x64\Release\BentleyProjectTests.exe` (or `x64\Debug\...` for a Debug build).

## Running

```
BentleyProject.exe <pre.data> <post.data> [ax ay bx by]
```

- `pre.data` / `post.data`: the raw pre- and post-eruption heightmap files
  from `st-helens.zip` (512x512, row-major, 1 byte/pixel).
- `ax ay bx by` (optional): pixel coordinates of path endpoints A and B, each
  in `[0, 511]`. Defaults to opposite corners, `(0,0) -> (511,511)`.

Example:

```
BentleyProject.exe data\st-helens-pre.data data\st-helens-post.data 100 50 400 300
```

prints the pre- and post-eruption surface distance for that path in meters,
and their difference.

### Getting the data

Download `st-helens.zip` from the link in the project prompt and extract the
two `.data` files (the `.png` files are reference images only, not read by
this program). This repo does not include the data files or a fixed path
convention for them -- pass whatever paths you extracted them to as the
first two arguments.

## Testing

`BentleyProjectTests` is a real, buildable test target (no external test
framework -- a small `Check()`/`CheckTs()` helper in `test_util.h` that
prints PASS/FAIL per case and returns a failure count) covering:

- `findCrossings`: a grid-aligned path, a diagonal-aligned path, a generic
  multi-cell path, single-cell diagonal crossings, `A == B`, a full-grid
  (511,511) stress test, and `A->B`/`B->A` symmetry.
- `planeZ`/`cellHeightAt`: known-slope hand computations, a flat heightmap,
  a single-vertex "bump" (checking both triangles and continuity across the
  shared diagonal edge), and the far-boundary clamp.
- `surfaceDistance`: flat terrain equals `30 * 2D pixel distance`, a
  hand-computed single-cell diagonal slope, `A->B == B->A` symmetry, and
  surface distance never falling below the flat-terrain lower bound.
- `HeightMap`: loads known byte values correctly and rejects files that
  aren't exactly 512x512 bytes (or don't exist).

Build and run it like any other project in the solution:

```
BentleyProjectTests.exe
```

Exits 0 if everything passed, 1 otherwise, with one `PASS`/`FAIL` line per
check.

## AI usage disclosure

This project was built with Claude Code (Anthropic), using Claude models. AI
assistance was used throughout: designing and implementing the crossing-walk
algorithm, the barycentric triangle height interpolation, the heightmap
loader, CLI wiring, and this README. The triangulation convention (diagonal
direction) was verified against the reference image embedded in the project
prompt document, not assumed. All code was compiled and run against unit
tests during development (see `Testing` above); an initial implementation
that assumed the wrong diagonal direction was caught this way and corrected
before being relied on.

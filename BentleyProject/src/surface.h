#pragma once

#include <functional>
#include <vector>

namespace terrain
{

struct Point2
{
    double x = 0.0;
    double y = 0.0;
};

struct Point3
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

// Finds every parameter t in [0,1] along the segment from a to b where it
// crosses an integer grid line (x = integer or y = integer) or a cell
// diagonal (the bottom-left -> top-right split, i.e. x + y = integer, per
// the reference diagram).
//
// Implemented as a literal cell-by-cell walk: step from cell to cell via
// whichever grid boundary (x or y) is hit next, and within each cell check
// whether that cell's diagonal is crossed before the exit boundary.
//
// Result is sorted ascending, always includes 0.0 and 1.0, and crossings
// within epsilon of each other are deduplicated. Assumes a and b are within
// the valid grid domain; bounds checking is the caller's job.
std::vector<double> findCrossings(Point2 a, Point2 b);

// Returns the height in meters at integer grid vertex (x, y).
using HeightFn = std::function<double(int x, int y)>;

// Evaluates the plane through three 3D points at p via barycentric weights.
// The three points need not form a triangle containing p -- this is the
// affine extension of the plane, which is what makes each straight
// sub-segment of a path map to a straight 3D segment.
double planeZ(Point3 p0, Point3 p1, Point3 p2, Point2 p);

// Interpolates height (in meters) at fractional grid coordinates p, using
// the plane of whichever triangle of its containing cell p falls in, per
// the bottom-left -> top-right diagonal split. gridWidth/gridHeight give
// the number of vertices per axis (e.g. 512), used to clamp the containing
// cell so points exactly on the far boundary (x or y at the last vertex)
// resolve to the last valid cell rather than reading past it.
double cellHeightAt(Point2 p, int gridWidth, int gridHeight, const HeightFn& heightAt);

// Computes the surface distance (in meters) along the triangulated terrain
// from pixel coordinates a to b. heightAt returns height in meters at each
// integer grid vertex; horizontalScaleMeters is the meters-per-pixel
// spacing shared by x and y.
//
// This generic form is what makes the algorithm testable against synthetic
// terrain (see BentleyProjectTests). For the top-level "just a heightmap
// and two points" API, see the surfaceDistance(const HeightMap&, ...)
// overload in heightmap.h, which supplies gridWidth/gridHeight/
// horizontalScaleMeters from the heightmap itself.
double surfaceDistance(Point2 a, Point2 b, int gridWidth, int gridHeight, const HeightFn& heightAt,
                        double horizontalScaleMeters);

}  // namespace terrain

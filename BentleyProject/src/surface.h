#pragma once

#include <functional>
#include <vector>

namespace terrain {

// Finds every parameter t in [0,1] along the segment from (ax,ay) to (bx,by)
// where it crosses an integer grid line (x = integer or y = integer) or a
// cell diagonal (the bottom-left -> top-right split, i.e. x + y = integer,
// per the reference diagram).
//
// Implemented as a literal cell-by-cell walk: step from cell to cell via
// whichever grid boundary (x or y) is hit next, and within each cell check
// whether that cell's diagonal is crossed before the exit boundary.
//
// Result is sorted ascending, always includes 0.0 and 1.0, and crossings
// within epsilon of each other are deduplicated. Assumes (ax,ay) and (bx,by)
// are within the valid grid domain; bounds checking is the caller's job.
std::vector<double> findCrossings(double ax, double ay, double bx, double by);

// Returns the height in meters at integer grid vertex (x, y).
using HeightFn = std::function<double(int x, int y)>;

// Evaluates the plane through three 3D points at (x, y) via barycentric
// weights. The three points need not form a triangle containing (x, y) --
// this is the affine extension of the plane, which is what makes each
// straight sub-segment of a path map to a straight 3D segment.
double planeZ(double x0, double y0, double z0, double x1, double y1, double z1, double x2,
              double y2, double z2, double x, double y);

// Interpolates height (in meters) at fractional grid coordinates (x, y),
// using the plane of whichever triangle of its containing cell (x, y) falls
// in, per the bottom-left -> top-right diagonal split. gridWidth/gridHeight
// give the number of vertices per axis (e.g. 512), used to clamp the
// containing cell so points exactly on the far boundary (x or y at the last
// vertex) resolve to the last valid cell rather than reading past it.
double cellHeightAt(double x, double y, int gridWidth, int gridHeight, const HeightFn& heightAt);

// Computes the surface distance (in meters) along the triangulated terrain
// from pixel coordinates (ax,ay) to (bx,by). heightAt returns height in
// meters at each integer grid vertex; horizontalScaleMeters is the
// meters-per-pixel spacing shared by x and y.
double surfaceDistance(double ax, double ay, double bx, double by, int gridWidth, int gridHeight,
                        const HeightFn& heightAt, double horizontalScaleMeters);

}  // namespace terrain

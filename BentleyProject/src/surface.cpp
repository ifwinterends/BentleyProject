#include "surface.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace terrain
{

namespace
{
// Floating-point comparisons throughout this file use kEps instead of exact
// equality, since t-values computed by different arithmetic paths (e.g. a
// grid-line crossing vs. a diagonal crossing that happen to land on the same
// point) won't be bit-for-bit identical.
constexpr double kEps = 1e-9;
// Sentinel for "this line family isn't crossed by this segment" (used when
// deltaX or deltaY is ~0, i.e. the path doesn't move along that axis at
// all). std::min() against a finite value always picks the finite one.
constexpr double kInf = std::numeric_limits<double>::infinity();

// findCrossings walks the segment cell-by-cell, crossing one of three line
// families per step (vertical grid lines, horizontal grid lines, or the
// diagonal family). A correct walk crosses each family at most about once
// per unit of travel along that axis, so the true number of iterations is
// bounded by a small multiple of the segment's pixel-space length. These
// three constants build a generous upper bound on that count:
constexpr int kLineFamilyCount = 3;      // vertical + horizontal + diagonal
constexpr int kMinCrossingsPadding = 4;  // headroom for very short/sub-cell segments
constexpr int kSafetyMargin = 16;        // flat extra buffer on top of the above
}  // namespace

// t is the standard "parametric distance along the segment" convention:
// t=0 is point a, t=1 is point b, and any point on the segment is
// a + t*(b-a). Everything below works in terms of t so that grid-line
// crossings, diagonal crossings, and the segment's own endpoints can all be
// sorted into one timeline regardless of which axis produced them.
std::vector<double> findCrossings(Point2 a, Point2 b)
{
    const double startX = a.x, startY = a.y, endX = b.x, endY = b.y;

    // The endpoints themselves always count as "crossings" -- they're the
    // start and end of the first/last piece even if the segment never
    // touches a grid line or diagonal in between.
    std::vector<double> crossings{0.0, 1.0};

    const double deltaX = endX - startX;
    const double deltaY = endY - startY;

    if (std::fabs(deltaX) < kEps && std::fabs(deltaY) < kEps)
    {
        return crossings;  // A == B, nothing to walk
    }

    // Which direction (if any) the path moves along each axis. Used both to
    // know which grid line is "next" in that axis and, via kInf below, to
    // skip an axis the path doesn't move along at all.
    const int stepX = (deltaX > kEps) ? 1 : (deltaX < -kEps ? -1 : 0);
    const int stepY = (deltaY > kEps) ? 1 : (deltaY < -kEps ? -1 : 0);

    // The grid cell containing the starting point. cellX/cellY track "which
    // cell are we currently walking through" and get updated every time the
    // loop below crosses into a new one.
    int cellX = static_cast<int>(std::floor(startX));
    int cellY = static_cast<int>(std::floor(startY));

    double t = 0.0;
    const int maxSteps = kLineFamilyCount * (static_cast<int>(std::fabs(deltaX)) +
                                              static_cast<int>(std::fabs(deltaY)) + kMinCrossingsPadding) +
                          kSafetyMargin;

    // Main walk: each iteration figures out where the segment exits the
    // current cell (tExit), records any diagonal crossing inside that cell,
    // then advances cellX/cellY/t to the next cell and repeats until tExit
    // reaches the end of the segment (t=1).
    int guard = 0;
    for (; guard < maxSteps && t < 1.0 - kEps; ++guard)
    {
        // tNextX/tNextY are the t-values at which the segment would cross
        // the next vertical/horizontal grid line ahead of it, found by
        // solving startX + t*deltaX = <that grid line's x> for t (and the
        // same for y). kInf means "this axis isn't moving, so it never
        // crosses another line on it."
        double tNextX = kInf;
        if (stepX > 0) tNextX = ((cellX + 1) - startX) / deltaX;
        else if (stepX < 0) tNextX = (cellX - startX) / deltaX;

        double tNextY = kInf;
        if (stepY > 0) tNextY = ((cellY + 1) - startY) / deltaY;
        else if (stepY < 0) tNextY = (cellY - startY) / deltaY;

        // Whichever boundary (x, y, or the segment's own end at t=1) comes
        // first is where the current cell is exited.
        const double tExit = std::min({tNextX, tNextY, 1.0});

        // This cell's diagonal runs bottom-left -> top-right, i.e. it lies on
        // x + y = cellX + cellY + 1. Skip when the path is parallel to that
        // family (deltaX == -deltaY, including deltaX=deltaY=0).
        if (std::fabs(deltaX + deltaY) > kEps)
        {
            // Same idea as tNextX/tNextY above, but solving for where
            // x(t) + y(t) equals this cell's diagonal constant instead of a
            // single axis's grid line.
            const double tDiag = ((cellX + cellY + 1) - (startX + startY)) / (deltaX + deltaY);
            // Only counts if it's strictly inside this cell's [t, tExit)
            // span -- otherwise it's coincident with a grid-line crossing
            // already being recorded (or outside this cell entirely).
            if (tDiag > t + kEps && tDiag < tExit - kEps)
            {
                crossings.push_back(tDiag);
            }
        }

        if (tExit >= 1.0 - kEps)
        {
            break;  // Reached point b; the walk is done.
        }

        crossings.push_back(tExit);

        // Advance to the next cell. If both boundaries are hit together
        // (path passes exactly through a vertex), advance both.
        if (std::fabs(tExit - tNextX) < kEps) cellX += stepX;
        if (std::fabs(tExit - tNextY) < kEps) cellY += stepY;

        t = tExit;
    }

    // The loop only exits via the "break" above once tExit reaches the end
    // of the segment; guard only reaches maxSteps if some iteration failed
    // to advance t (an epsilon comparison didn't trigger as expected). That
    // means the walk is stuck, not just slow, so fail loudly instead of
    // silently returning a truncated (and wrong) crossing list.
    if (guard >= maxSteps)
    {
        throw std::logic_error("findCrossings: exceeded max iteration bound without completing "
                                "the walk; an epsilon comparison failed to make progress");
    }

    // Crossings were appended in whatever order the walk found them (grid
    // crossings and diagonal crossings interleaved); sort into timeline
    // order and drop near-duplicate t-values (e.g. a grid line and a
    // diagonal met at the same point, or the walk's own start/end).
    std::sort(crossings.begin(), crossings.end());
    crossings.erase(std::unique(crossings.begin(), crossings.end(),
                                 [](double lhs, double rhs)
                                 {
                                     return std::fabs(lhs - rhs) < kEps;
                                 }),
                     crossings.end());
    return crossings;
}

// Barycentric interpolation: queryPoint's height is a weighted blend of the
// three vertices' heights, where each weight is the fraction of the
// triangle "closest to" that vertex (weight=1 exactly at that vertex,
// weight=0 along the opposite edge). Because weight0+weight1+weight2 == 1
// and each weight varies linearly across the plane, this reproduces exactly
// the flat plane through the three vertices -- including at points outside
// the triangle itself (extrapolation), which is fine since callers only
// ever ask for points known to be inside it.
double planeZ(Point3 vertex0, Point3 vertex1, Point3 vertex2, Point2 queryPoint)
{
    const double denominator = (vertex1.y - vertex2.y) * (vertex0.x - vertex2.x) +
                                (vertex2.x - vertex1.x) * (vertex0.y - vertex2.y);
    const double weight0 = ((vertex1.y - vertex2.y) * (queryPoint.x - vertex2.x) +
                             (vertex2.x - vertex1.x) * (queryPoint.y - vertex2.y)) /
                            denominator;
    const double weight1 = ((vertex2.y - vertex0.y) * (queryPoint.x - vertex2.x) +
                             (vertex0.x - vertex2.x) * (queryPoint.y - vertex2.y)) /
                            denominator;
    const double weight2 = 1.0 - weight0 - weight1;
    return weight0 * vertex0.z + weight1 * vertex1.z + weight2 * vertex2.z;
}

// Looks up which cell p falls in, which of that cell's two triangles p is
// on, and interpolates height on that triangle's plane.
double cellHeightAt(Point2 p, int gridWidth, int gridHeight, const HeightFn& heightAt)
{
    // clamp(): if p.x/p.y is exactly on the far edge of the grid (e.g.
    // x == gridWidth-1), floor(p.x) would be gridWidth-1, and "that cell's"
    // right-hand corner (cellX+1) would be out of bounds. Clamping keeps it
    // in the last real cell instead, whose right edge is that same point.
    const int cellX = std::clamp(static_cast<int>(std::floor(p.x)), 0, gridWidth - 2);
    const int cellY = std::clamp(static_cast<int>(std::floor(p.y)), 0, gridHeight - 2);

    // Heights (in meters) at the cell's four corners, straight from the
    // heightmap -- these are the only inputs to the plane math below.
    const double topLeftHeight = heightAt(cellX, cellY);
    const double topRightHeight = heightAt(cellX + 1, cellY);
    const double bottomLeftHeight = heightAt(cellX, cellY + 1);
    const double bottomRightHeight = heightAt(cellX + 1, cellY + 1);

    // p's position relative to the cell's top-left corner, in [0,1]x[0,1].
    const double localX = p.x - cellX;
    const double localY = p.y - cellY;

    // The cell's four corners as 3D points (x, y in grid/pixel space; z in
    // meters), ready to hand to planeZ.
    const Point3 topLeft{static_cast<double>(cellX), static_cast<double>(cellY), topLeftHeight};
    const Point3 topRight{static_cast<double>(cellX + 1), static_cast<double>(cellY), topRightHeight};
    const Point3 bottomLeft{static_cast<double>(cellX), static_cast<double>(cellY + 1),
                             bottomLeftHeight};
    const Point3 bottomRight{static_cast<double>(cellX + 1), static_cast<double>(cellY + 1),
                              bottomRightHeight};

    // Diagonal runs bottom-left -> top-right, i.e. localX + localY = 1 in
    // local cell coordinates. localX+localY<=1 is the triangle on the
    // top-left side (topLeft,topRight,bottomLeft); >=1 is the triangle on
    // the bottom-right side (topRight,bottomRight,bottomLeft). Points
    // exactly on the diagonal give the same z from either triangle, since
    // both include the shared topRight-bottomLeft edge.
    if (localX + localY <= 1.0)
    {
        return planeZ(topLeft, topRight, bottomLeft, p);
    }
    return planeZ(topRight, bottomRight, bottomLeft, p);
}

// Ties the pieces together: find every point where the 2D segment a->b
// crosses a triangle edge, convert each of those points into real-world 3D
// coordinates (meters), and sum the straight-line distance between each
// consecutive pair. That sum equals the true along-the-surface distance
// because each piece, by construction, lies entirely within a single flat
// triangle -- so its "surface" length and its Euclidean 3D length are the
// same thing.
double surfaceDistance(Point2 a, Point2 b, int gridWidth, int gridHeight, const HeightFn& heightAt,
                        double horizontalScaleMeters)
{
    const std::vector<double> crossings = findCrossings(a, b);
    const double pathDeltaX = b.x - a.x;
    const double pathDeltaY = b.y - a.y;

    // Converts a t-value from findCrossings back into a 3D point: walk to
    // that fraction of the way from a to b in pixel space, scale x/y up to
    // meters, and look up the interpolated height there.
    auto worldPoint = [&](double t) -> Point3
    {
        const double x = a.x + t * pathDeltaX;
        const double y = a.y + t * pathDeltaY;
        const double z = cellHeightAt({x, y}, gridWidth, gridHeight, heightAt);
        return {x * horizontalScaleMeters, y * horizontalScaleMeters, z};
    };

    double totalDistance = 0.0;
    Point3 previousPoint = worldPoint(crossings.front());
    // Each crossing sits exactly on the edge shared by the triangles on
    // either side of it, and both sides' planes agree on z there (they
    // interpolate between the same two shared vertices) -- so it's safe to
    // evaluate each piece's endpoints independently rather than tracking
    // triangle identity across pieces.
    for (size_t i = 1; i < crossings.size(); ++i)
    {
        const Point3 currentPoint = worldPoint(crossings[i]);
        // Straight-line 3D distance between this piece's two endpoints --
        // exact, not an approximation, because the piece lies on a flat
        // plane the whole way (see the function comment above).
        const double segmentDeltaX = currentPoint.x - previousPoint.x;
        const double segmentDeltaY = currentPoint.y - previousPoint.y;
        const double segmentDeltaZ = currentPoint.z - previousPoint.z;
        totalDistance += std::sqrt(segmentDeltaX * segmentDeltaX + segmentDeltaY * segmentDeltaY +
                                    segmentDeltaZ * segmentDeltaZ);
        previousPoint = currentPoint;
    }
    return totalDistance;
}

}  // namespace terrain

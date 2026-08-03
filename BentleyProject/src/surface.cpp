#include "surface.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace terrain
{

namespace
{
constexpr double kEps = 1e-9;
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

std::vector<double> findCrossings(Point2 a, Point2 b)
{
    const double startX = a.x, startY = a.y, endX = b.x, endY = b.y;

    std::vector<double> crossings{0.0, 1.0};

    const double deltaX = endX - startX;
    const double deltaY = endY - startY;

    if (std::fabs(deltaX) < kEps && std::fabs(deltaY) < kEps)
    {
        return crossings;  // A == B, nothing to walk
    }

    const int stepX = (deltaX > kEps) ? 1 : (deltaX < -kEps ? -1 : 0);
    const int stepY = (deltaY > kEps) ? 1 : (deltaY < -kEps ? -1 : 0);

    int cellX = static_cast<int>(std::floor(startX));
    int cellY = static_cast<int>(std::floor(startY));

    double t = 0.0;
    const int maxSteps = kLineFamilyCount * (static_cast<int>(std::fabs(deltaX)) +
                                              static_cast<int>(std::fabs(deltaY)) + kMinCrossingsPadding) +
                          kSafetyMargin;

    int guard = 0;
    for (; guard < maxSteps && t < 1.0 - kEps; ++guard)
    {
        double tNextX = kInf;
        if (stepX > 0) tNextX = ((cellX + 1) - startX) / deltaX;
        else if (stepX < 0) tNextX = (cellX - startX) / deltaX;

        double tNextY = kInf;
        if (stepY > 0) tNextY = ((cellY + 1) - startY) / deltaY;
        else if (stepY < 0) tNextY = (cellY - startY) / deltaY;

        const double tExit = std::min({tNextX, tNextY, 1.0});

        // This cell's diagonal runs bottom-left -> top-right, i.e. it lies on
        // x + y = cellX + cellY + 1. Skip when the path is parallel to that
        // family (deltaX == -deltaY, including deltaX=deltaY=0).
        if (std::fabs(deltaX + deltaY) > kEps)
        {
            const double tDiag = ((cellX + cellY + 1) - (startX + startY)) / (deltaX + deltaY);
            if (tDiag > t + kEps && tDiag < tExit - kEps)
            {
                crossings.push_back(tDiag);
            }
        }

        if (tExit >= 1.0 - kEps)
        {
            break;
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

    std::sort(crossings.begin(), crossings.end());
    crossings.erase(std::unique(crossings.begin(), crossings.end(),
                                 [](double lhs, double rhs)
                                 {
                                     return std::fabs(lhs - rhs) < kEps;
                                 }),
                     crossings.end());
    return crossings;
}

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

double cellHeightAt(Point2 p, int gridWidth, int gridHeight, const HeightFn& heightAt)
{
    const int cellX = std::clamp(static_cast<int>(std::floor(p.x)), 0, gridWidth - 2);
    const int cellY = std::clamp(static_cast<int>(std::floor(p.y)), 0, gridHeight - 2);

    const double topLeftHeight = heightAt(cellX, cellY);
    const double topRightHeight = heightAt(cellX + 1, cellY);
    const double bottomLeftHeight = heightAt(cellX, cellY + 1);
    const double bottomRightHeight = heightAt(cellX + 1, cellY + 1);

    const double localX = p.x - cellX;
    const double localY = p.y - cellY;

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

double surfaceDistance(Point2 a, Point2 b, int gridWidth, int gridHeight, const HeightFn& heightAt,
                        double horizontalScaleMeters)
{
    const std::vector<double> crossings = findCrossings(a, b);
    const double pathDeltaX = b.x - a.x;
    const double pathDeltaY = b.y - a.y;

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

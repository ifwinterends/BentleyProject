#include "surface.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace terrain {

namespace {
constexpr double kEps = 1e-9;
constexpr double kInf = std::numeric_limits<double>::infinity();
}  // namespace

std::vector<double> findCrossings(Point2 a, Point2 b) {
    const double ax = a.x, ay = a.y, bx = b.x, by = b.y;

    std::vector<double> ts{0.0, 1.0};

    const double dx = bx - ax;
    const double dy = by - ay;

    if (std::fabs(dx) < kEps && std::fabs(dy) < kEps) {
        return ts;  // A == B, nothing to walk
    }

    const int stepX = (dx > kEps) ? 1 : (dx < -kEps ? -1 : 0);
    const int stepY = (dy > kEps) ? 1 : (dy < -kEps ? -1 : 0);

    int cx = static_cast<int>(std::floor(ax));
    int cy = static_cast<int>(std::floor(ay));

    double t = 0.0;
    // Guard against a runaway loop if a boundary condition is mishandled;
    // a straight line can cross at most ~3 grid lines per unit step.
    const int maxSteps = 3 * (static_cast<int>(std::fabs(dx)) + static_cast<int>(std::fabs(dy)) + 4) + 16;

    for (int guard = 0; guard < maxSteps && t < 1.0 - kEps; ++guard) {
        double tNextX = kInf;
        if (stepX > 0) tNextX = ((cx + 1) - ax) / dx;
        else if (stepX < 0) tNextX = (cx - ax) / dx;

        double tNextY = kInf;
        if (stepY > 0) tNextY = ((cy + 1) - ay) / dy;
        else if (stepY < 0) tNextY = (cy - ay) / dy;

        const double tExit = std::min({tNextX, tNextY, 1.0});

        // This cell's diagonal runs bottom-left -> top-right, i.e. it lies on
        // x + y = cx + cy + 1. Skip when the path is parallel to that family
        // (dx == -dy, including dx=dy=0).
        if (std::fabs(dx + dy) > kEps) {
            const double tDiag = ((cx + cy + 1) - (ax + ay)) / (dx + dy);
            if (tDiag > t + kEps && tDiag < tExit - kEps) {
                ts.push_back(tDiag);
            }
        }

        if (tExit >= 1.0 - kEps) {
            break;
        }

        ts.push_back(tExit);

        // Advance to the next cell. If both boundaries are hit together
        // (path passes exactly through a vertex), advance both.
        if (std::fabs(tExit - tNextX) < kEps) cx += stepX;
        if (std::fabs(tExit - tNextY) < kEps) cy += stepY;

        t = tExit;
    }

    std::sort(ts.begin(), ts.end());
    ts.erase(std::unique(ts.begin(), ts.end(),
                          [](double a, double b) { return std::fabs(a - b) < kEps; }),
             ts.end());
    return ts;
}

double planeZ(Point3 p0, Point3 p1, Point3 p2, Point2 p) {
    const double denom = (p1.y - p2.y) * (p0.x - p2.x) + (p2.x - p1.x) * (p0.y - p2.y);
    const double w0 = ((p1.y - p2.y) * (p.x - p2.x) + (p2.x - p1.x) * (p.y - p2.y)) / denom;
    const double w1 = ((p2.y - p0.y) * (p.x - p2.x) + (p0.x - p2.x) * (p.y - p2.y)) / denom;
    const double w2 = 1.0 - w0 - w1;
    return w0 * p0.z + w1 * p1.z + w2 * p2.z;
}

double cellHeightAt(Point2 p, int gridWidth, int gridHeight, const HeightFn& heightAt) {
    const int cx = std::clamp(static_cast<int>(std::floor(p.x)), 0, gridWidth - 2);
    const int cy = std::clamp(static_cast<int>(std::floor(p.y)), 0, gridHeight - 2);

    const double zTL = heightAt(cx, cy);
    const double zTR = heightAt(cx + 1, cy);
    const double zBL = heightAt(cx, cy + 1);
    const double zBR = heightAt(cx + 1, cy + 1);

    const double u = p.x - cx;
    const double v = p.y - cy;

    const Point3 tl{static_cast<double>(cx), static_cast<double>(cy), zTL};
    const Point3 tr{static_cast<double>(cx + 1), static_cast<double>(cy), zTR};
    const Point3 bl{static_cast<double>(cx), static_cast<double>(cy + 1), zBL};
    const Point3 br{static_cast<double>(cx + 1), static_cast<double>(cy + 1), zBR};

    // Diagonal runs bottom-left -> top-right, i.e. u + v = 1 in local cell
    // coordinates. u+v<=1 is the TL-side triangle (TL,TR,BL); u+v>=1 is the
    // BR-side triangle (TR,BR,BL). Points exactly on the diagonal give the
    // same z from either triangle, since both include the shared TR-BL edge.
    if (u + v <= 1.0) {
        return planeZ(tl, tr, bl, p);
    }
    return planeZ(tr, br, bl, p);
}

double surfaceDistance(Point2 a, Point2 b, int gridWidth, int gridHeight, const HeightFn& heightAt,
                        double horizontalScaleMeters) {
    const std::vector<double> ts = findCrossings(a, b);
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;

    auto worldPoint = [&](double t) -> Point3 {
        const double x = a.x + t * dx;
        const double y = a.y + t * dy;
        const double z = cellHeightAt({x, y}, gridWidth, gridHeight, heightAt);
        return {x * horizontalScaleMeters, y * horizontalScaleMeters, z};
    };

    double total = 0.0;
    Point3 prev = worldPoint(ts.front());
    // Each ts[i] sits exactly on the edge shared by the triangles on either
    // side of it, and both sides' planes agree on z there (they interpolate
    // between the same two shared vertices) -- so it's safe to evaluate each
    // piece's endpoints independently rather than tracking triangle identity
    // across pieces.
    for (size_t i = 1; i < ts.size(); ++i) {
        const Point3 cur = worldPoint(ts[i]);
        const double ddx = cur.x - prev.x;
        const double ddy = cur.y - prev.y;
        const double ddz = cur.z - prev.z;
        total += std::sqrt(ddx * ddx + ddy * ddy + ddz * ddz);
        prev = cur;
    }
    return total;
}

}  // namespace terrain

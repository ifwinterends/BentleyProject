#include "surface.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace terrain {

namespace {
constexpr double kEps = 1e-9;
constexpr double kInf = std::numeric_limits<double>::infinity();
}  // namespace

std::vector<double> findCrossings(double ax, double ay, double bx, double by) {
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

double planeZ(double x0, double y0, double z0, double x1, double y1, double z1, double x2,
              double y2, double z2, double x, double y) {
    const double denom = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2);
    const double w0 = ((y1 - y2) * (x - x2) + (x2 - x1) * (y - y2)) / denom;
    const double w1 = ((y2 - y0) * (x - x2) + (x0 - x2) * (y - y2)) / denom;
    const double w2 = 1.0 - w0 - w1;
    return w0 * z0 + w1 * z1 + w2 * z2;
}

double cellHeightAt(double x, double y, int gridWidth, int gridHeight, const HeightFn& heightAt) {
    const int cx = std::clamp(static_cast<int>(std::floor(x)), 0, gridWidth - 2);
    const int cy = std::clamp(static_cast<int>(std::floor(y)), 0, gridHeight - 2);

    const double zTL = heightAt(cx, cy);
    const double zTR = heightAt(cx + 1, cy);
    const double zBL = heightAt(cx, cy + 1);
    const double zBR = heightAt(cx + 1, cy + 1);

    const double u = x - cx;
    const double v = y - cy;

    // Diagonal runs bottom-left -> top-right, i.e. u + v = 1 in local cell
    // coordinates. u+v<=1 is the TL-side triangle (TL,TR,BL); u+v>=1 is the
    // BR-side triangle (TR,BR,BL). Points exactly on the diagonal give the
    // same z from either triangle, since both include the shared TR-BL edge.
    if (u + v <= 1.0) {
        return planeZ(cx, cy, zTL, cx + 1, cy, zTR, cx, cy + 1, zBL, x, y);
    }
    return planeZ(cx + 1, cy, zTR, cx + 1, cy + 1, zBR, cx, cy + 1, zBL, x, y);
}

double surfaceDistance(double ax, double ay, double bx, double by, int gridWidth, int gridHeight,
                        const HeightFn& heightAt, double horizontalScaleMeters) {
    const std::vector<double> ts = findCrossings(ax, ay, bx, by);
    const double dx = bx - ax;
    const double dy = by - ay;

    auto worldPoint = [&](double t) -> std::array<double, 3> {
        const double x = ax + t * dx;
        const double y = ay + t * dy;
        const double z = cellHeightAt(x, y, gridWidth, gridHeight, heightAt);
        return {x * horizontalScaleMeters, y * horizontalScaleMeters, z};
    };

    double total = 0.0;
    std::array<double, 3> prev = worldPoint(ts.front());
    // Each ts[i] sits exactly on the edge shared by the triangles on either
    // side of it, and both sides' planes agree on z there (they interpolate
    // between the same two shared vertices) -- so it's safe to evaluate each
    // piece's endpoints independently rather than tracking triangle identity
    // across pieces.
    for (size_t i = 1; i < ts.size(); ++i) {
        const std::array<double, 3> cur = worldPoint(ts[i]);
        const double ddx = cur[0] - prev[0];
        const double ddy = cur[1] - prev[1];
        const double ddz = cur[2] - prev[2];
        total += std::sqrt(ddx * ddx + ddy * ddy + ddz * ddz);
        prev = cur;
    }
    return total;
}

}  // namespace terrain

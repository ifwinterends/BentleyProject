#include "test_crossings.h"

#include "surface.h"
#include "test_util.h"

#include <cstdio>
#include <exception>
#include <vector>

using terrain::findCrossings;

namespace tests
{

namespace
{

void PrintTs(const std::vector<double>& ts)
{
    for (double t : ts) std::printf("%.6f ", t);
    std::printf("\n");
}

bool CheckTs(const char* name, const std::vector<double>& got, const std::vector<double>& expected)
{
    bool ok = got.size() == expected.size();
    if (ok)
    {
        for (size_t i = 0; i < got.size(); ++i)
        {
            if (!NearlyEqual(got[i], expected[i]))
            {
                ok = false;
                break;
            }
        }
    }
    std::printf("[%s] %s\n  got:      ", name, ok ? "PASS" : "FAIL");
    PrintTs(got);
    std::printf("  expected: ");
    PrintTs(expected);
    return ok;
}

}  // namespace

int RunFindCrossingsTests()
{
    int failures = 0;

    // Horizontal path exactly on a grid line: y=2, x from 0 to 5. Each cell's
    // diagonal crossing coincides exactly with the x-grid-line exit, so no
    // extra interior crossings register.
    {
        auto ts = findCrossings({0, 2}, {5, 2});
        std::vector<double> expected{0.0, 0.2, 0.4, 0.6, 0.8, 1.0};
        if (!CheckTs("horizontal-on-gridline", ts, expected)) ++failures;
    }

    // Path with slope +1 starting exactly on a diagonal (0.5+0.5=1=cell(0,0)'s
    // diagonal x+y=1). Since diagonals run bottom-left->top-right (x+y=const),
    // a slope+1 path is NOT parallel to them, so it re-crosses a diagonal in
    // every cell it enters: (1.5,1.5) is on cell(1,1)'s diagonal x+y=3 at t=0.5.
    {
        auto ts = findCrossings({0.5, 0.5}, {2.5, 2.5});
        std::vector<double> expected{0.0, 0.25, 0.5, 0.75, 1.0};
        if (!CheckTs("diagonal-aligned", ts, expected)) ++failures;
    }

    // Generic path (0,0) -> (3,2): x=1,2,3 => t=1/3,2/3,1 ; y=1,2 => t=1/2,1.
    // Diagonal family is x+y=cx+cy+1; this path crosses one diagonal in each
    // of the 4 cells it passes through: (0,0)@t=0.2, (1,0)@t=0.4, (1,1)@t=0.6,
    // (2,1)@t=0.8.
    {
        auto ts = findCrossings({0, 0}, {3, 2});
        std::vector<double> expected{0.0, 0.2, 1.0 / 3, 0.4, 0.5, 0.6, 2.0 / 3, 0.8, 1.0};
        if (!CheckTs("generic-3x2", ts, expected)) ++failures;
    }

    // Path that crosses a diagonal within a single cell (0,0), not on a grid
    // line: horizontal at y=0.5. Diagonal x+y=1 crossed where x(t)+0.5 = 1
    // => x(t) = 0.5 => t = (0.5-0.1)/0.8 = 0.5.
    {
        auto ts = findCrossings({0.1, 0.5}, {0.9, 0.5});
        std::vector<double> expected{0.0, 0.5, 1.0};
        if (!CheckTs("single-cell-diagonal-cross", ts, expected)) ++failures;
    }

    // Path exactly along a cell diagonal (slope -1, coincident with x+y=1):
    // A=(0.1,0.9) -> B=(0.9,0.1), both endpoints satisfy x+y=1.0. dx+dy=0 so
    // the diagonal family is skipped entirely (parallel), and it never
    // reaches an integer x or y boundary, so there are no interior crossings.
    {
        auto ts = findCrossings({0.1, 0.9}, {0.9, 0.1});
        std::vector<double> expected{0.0, 1.0};
        if (!CheckTs("diagonal-coincident", ts, expected)) ++failures;
    }

    // Vertical path: x=1.5 (col 1) constant, y from 0 to 3 => y=1,2 crossings
    // at t=1/3,2/3. Diagonal per cell (x+y=cx+cy+1): cell(1,0) => y=0.5 =>
    // t=1/6; cell(1,1) => y=1.5 => t=1/2; cell(1,2) => y=2.5 => t=5/6.
    {
        auto ts = findCrossings({1.5, 0}, {1.5, 3});
        std::vector<double> expected{0.0, 1.0 / 6, 1.0 / 3, 0.5, 2.0 / 3, 5.0 / 6, 1.0};
        if (!CheckTs("vertical-with-diagonals", ts, expected)) ++failures;
    }

    // A == B
    {
        auto ts = findCrossings({4.2, 7.7}, {4.2, 7.7});
        std::vector<double> expected{0.0, 1.0};
        if (!CheckTs("a-equals-b", ts, expected)) ++failures;
    }

    // Stress test: a near-maximal diagonal across the full 512x512 grid
    // crosses roughly 3*511 lines (x, y, and diagonal families combined).
    // Exercises the maxSteps guard at real production scale -- must
    // complete without throwing the "exceeded max iteration bound" error.
    {
        try
        {
            auto ts = findCrossings({0.0, 0.0}, {511.0, 511.0});
            bool ok = ts.size() > 500;
            std::printf("[full-grid-diagonal] %s crossings=%zu\n", ok ? "PASS" : "FAIL", ts.size());
            if (!ok) ++failures;
        }
        catch (const std::exception& e)
        {
            std::printf("[full-grid-diagonal] FAIL threw: %s\n", e.what());
            ++failures;
        }
    }

    // Symmetry: crossings for A->B and B->A should be time-reversed (1-t) mirrors.
    {
        auto ts1 = findCrossings({0.3, 4.7}, {6.6, 1.1});
        auto ts2 = findCrossings({6.6, 1.1}, {0.3, 4.7});
        bool ok = ts1.size() == ts2.size();
        if (ok)
        {
            for (size_t i = 0; i < ts1.size(); ++i)
            {
                if (!NearlyEqual(ts1[i], 1.0 - ts2[ts2.size() - 1 - i]))
                {
                    ok = false;
                    break;
                }
            }
        }
        std::printf("[symmetry] %s\n  A->B: ", ok ? "PASS" : "FAIL");
        PrintTs(ts1);
        std::printf("  B->A: ");
        PrintTs(ts2);
        if (!ok) ++failures;
    }

    return failures;
}

}  // namespace tests

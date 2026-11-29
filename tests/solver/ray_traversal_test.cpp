#include "ray.hpp"

#include <cmath>
#include <map>
#include <set>
#include <utility>

#include <gtest/gtest.h>

namespace {
    using RfSim::Solver::Crossing;
    using RfSim::Solver::RayTraversal2D;
    using RfSim::Solver::Vec2D;

    using Cell = std::pair<int, int>;

    Cell toCell(const Vec2D<int> v) {
        return {v.x, v.y};
    }

    TEST(RayTraversal2DTest, StepsAlongPositiveX) {
        RayTraversal2D rt({.x = 0.5F, .y = 0.5F}, {.x = 1.0F, .y = 0.0F}, {.x = 0, .y = 0});
        EXPECT_EQ(toCell(rt.pos()), Cell(0, 0));
        EXPECT_FLOAT_EQ(rt.tEntry(), 0.0F);
        EXPECT_FLOAT_EQ(rt.tExit(), 0.5F);

        rt.advance();
        EXPECT_EQ(toCell(rt.pos()), Cell(1, 0));
        EXPECT_EQ(toCell(rt.prevPos()), Cell(0, 0));
        EXPECT_EQ(rt.lastCrossing(), Crossing::X);
        EXPECT_FLOAT_EQ(rt.tEntry(), 0.5F);
        EXPECT_FLOAT_EQ(rt.tExit(), 1.5F);

        const auto entry = rt.entryPoint();
        EXPECT_FLOAT_EQ(entry.x, 1.0F);
        EXPECT_FLOAT_EQ(entry.y, 0.5F);
    }

    TEST(RayTraversal2DTest, StepsAlongNegativeY) {
        RayTraversal2D rt({.x = 2.5F, .y = 3.25F}, {.x = 0.0F, .y = -1.0F}, {.x = 2, .y = 3});
        EXPECT_FLOAT_EQ(rt.tExit(), 0.25F);

        rt.advance();
        EXPECT_EQ(toCell(rt.pos()), Cell(2, 2));
        EXPECT_EQ(rt.lastCrossing(), Crossing::Y);

        const auto entry = rt.entryPoint();
        EXPECT_FLOAT_EQ(entry.x, 2.5F);
        EXPECT_FLOAT_EQ(entry.y, 3.0F); // shared boundary between rows 2 and 3
    }

    TEST(RayTraversal2DTest, ExactDiagonalCrossesCorners) {
        const float c = std::sqrt(0.5F);
        RayTraversal2D rt({.x = 0.5F, .y = 0.5F}, {.x = c, .y = c}, {.x = 0, .y = 0});

        for (int i = 1; i <= 5; ++i) {
            rt.advance();
            EXPECT_EQ(rt.lastCrossing(), Crossing::Corner) << "step " << i;
            EXPECT_EQ(toCell(rt.pos()), Cell(i, i));

            const auto [viaX, viaY] = rt.skippedCells();
            EXPECT_EQ(toCell(viaX), Cell(i, i - 1));
            EXPECT_EQ(toCell(viaY), Cell(i - 1, i));

            const auto entry = rt.entryPoint();
            EXPECT_FLOAT_EQ(entry.x, static_cast<float>(i));
            EXPECT_FLOAT_EQ(entry.y, static_cast<float>(i));
        }
    }

    TEST(RayTraversal2DTest, OriginOnBoundaryStartsWithZeroLengthSegment) {
        // Reflected child rays start on the boundary of their start cell.
        RayTraversal2D rt({.x = 1.0F, .y = 0.5F}, {.x = -1.0F, .y = 0.0F}, {.x = 0, .y = 0});
        EXPECT_EQ(toCell(rt.pos()), Cell(0, 0));
        EXPECT_FLOAT_EQ(rt.tExit(), 1.0F);
        rt.advance();
        EXPECT_EQ(toCell(rt.pos()), Cell(-1, 0));
    }

    /**
     * Regression test for the corner tolerance. A corner crossing steps both axes at once and skips the
     * two side cells. With a tolerance relative to t (1e-5 * t), at t ~ 4000 px crossings up to 0.04 px
     * apart were merged into corners, so cells crossed over a few hundredths of a pixel were never visited.
     * Every cell the exact line spends at least 0.01 px in must be visited.
     */
    TEST(RayTraversal2DTest, FarFromOriginVisitsEveryCellCrossedOverMoreThanTolerance) {
        constexpr double angle = 0.3;
        constexpr double maxT = 4000.0;
        constexpr double minSegment = 0.01;
        const Vec2D<float> origin{.x = 0.5F, .y = 0.5F};
        const Vec2D<float> dir{.x = static_cast<float>(std::cos(angle)), .y = static_cast<float>(std::sin(angle))};

        std::set<Cell> visited;
        RayTraversal2D rt(origin, dir, {.x = 0, .y = 0});
        while (static_cast<double>(rt.tEntry()) < maxT) {
            visited.insert(toCell(rt.pos()));
            rt.advance();
        }

        // Exact (double) segment length of the line inside each cell, from consecutive boundary crossings.
        std::map<Cell, double> lengthInCell;
        const double ox = origin.x;
        const double oy = origin.y;
        const double dx = dir.x;
        const double dy = dir.y;
        double t = 0.0;
        double nextX = (1.0 - ox) / dx;
        double nextY = (1.0 - oy) / dy;
        while (t < maxT - 1.0) {
            const double tNext = std::min(nextX, nextY);
            const double tMid = 0.5 * (t + tNext);
            const Cell cell{static_cast<int>(std::floor(ox + (tMid * dx))),
                            static_cast<int>(std::floor(oy + (tMid * dy)))};
            lengthInCell[cell] += tNext - t;
            t = tNext;
            if (nextX <= nextY) nextX += 1.0 / dx;
            else nextY += 1.0 / dy;
        }

        size_t checked = 0;
        for (const auto &[cell, length]: lengthInCell) {
            if (length < minSegment) continue;
            ++checked;
            EXPECT_TRUE(visited.contains(cell))
                << "cell (" << cell.first << ", " << cell.second << ") crossed over " << length << " px was skipped";
        }
        EXPECT_GT(checked, 4000U);
    }
}

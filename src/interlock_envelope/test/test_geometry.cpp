// Copyright (c) 2026 Muddassir Lateef
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#include <gtest/gtest.h>

#include <cmath>

#include "interlock_envelope/geometry.hpp"

using interlock_envelope::Polygon;
using interlock_envelope::advance;
using interlock_envelope::contains;
using interlock_envelope::overlap;
using interlock_envelope::to_world;

namespace
{
const Polygon kSquare{{0, 0}, {2, 0}, {2, 2}, {0, 2}};
}  // namespace

TEST(Geometry, ContainsPoint)
{
  EXPECT_TRUE(contains(kSquare, {1, 1}));
  EXPECT_FALSE(contains(kSquare, {3, 1}));
}

TEST(Geometry, OverlapCases)
{
  EXPECT_TRUE(overlap(kSquare, {{1, 1}, {3, 1}, {3, 3}, {1, 3}}));  // crossing corners
  EXPECT_TRUE(overlap(kSquare, {{0.5, 0.5}, {1, 0.5}, {1, 1}}));    // one inside the other
  EXPECT_TRUE(overlap({{0.5, 0.5}, {1, 0.5}, {1, 1}}, kSquare));
  EXPECT_TRUE(overlap(kSquare, {{-1, 0.9}, {3, 0.9}, {3, 1.1}, {-1, 1.1}}));  // no vertex inside
  EXPECT_TRUE(overlap(kSquare, {{2, 0}, {4, 0}, {4, 2}, {2, 2}}));  // shared edge
  EXPECT_TRUE(overlap(kSquare, kSquare));
  EXPECT_FALSE(overlap(kSquare, {{2.01, 0}, {4, 0}, {4, 2}, {2.01, 2}}));
}

TEST(Geometry, TransformTurnsThenMoves)
{
  const auto moved = to_world({{1, 0}}, {5, 5, M_PI / 2});
  EXPECT_NEAR(moved[0].x, 5, 1e-9);
  EXPECT_NEAR(moved[0].y, 6, 1e-9);
}

TEST(Geometry, AdvanceStraightTurningAndReverse)
{
  EXPECT_NEAR(advance({0, 0, 0}, 1, 0, 2).x, 2, 1e-9);
  EXPECT_NEAR(advance({0, 0, 0}, -1, 0, 2).x, -2, 1e-9);
  const auto quarter = advance({0, 0, 0}, 1, 1, M_PI / 2);  // quarter circle of radius 1
  EXPECT_NEAR(quarter.x, 1, 1e-9);
  EXPECT_NEAR(quarter.y, 1, 1e-9);
  EXPECT_NEAR(quarter.yaw, M_PI / 2, 1e-9);
  const auto spin = advance({3, 4, 0}, 0, 1, 1);
  EXPECT_NEAR(spin.x, 3, 1e-9);
  EXPECT_NEAR(spin.y, 4, 1e-9);
}

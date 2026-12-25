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

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "interlock_hardware/fork_motion.hpp"

using interlock_hardware::ForkLimits;
using interlock_hardware::ForkMotion;

namespace
{
constexpr ForkLimits kLimits{0.0, 1.5, 0.2, 0.4};
constexpr double kDt = 0.002;
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

struct Trace
{
  double position;
  double top_speed;
  double top_acceleration;
  double highest;
  double lowest;
};

Trace run(ForkMotion & motion, double position, double seconds)
{
  Trace t{position, 0.0, 0.0, position, position};
  double previous = 0.0;
  for (int i = 0; i < static_cast<int>(seconds / kDt); ++i) {
    const double v = motion.update(t.position, kDt);
    t.position += v * kDt;
    t.top_speed = std::max(t.top_speed, std::abs(v));
    t.top_acceleration = std::max(t.top_acceleration, std::abs(v - previous) / kDt);
    t.highest = std::max(t.highest, t.position);
    t.lowest = std::min(t.lowest, t.position);
    previous = v;
  }
  return t;
}
}  // namespace

TEST(ForkMotion, ReachesTargetWithinLimits)
{
  ForkMotion motion(kLimits);
  motion.reset(0.0);
  EXPECT_TRUE(motion.set_target(1.0));
  const Trace t = run(motion, 0.0, 8.0);
  EXPECT_NEAR(t.position, 1.0, 1e-3);
  EXPECT_LE(t.top_speed, kLimits.max_velocity + 1e-9);
  EXPECT_LE(t.top_acceleration, kLimits.max_acceleration + 1e-6);
  EXPECT_LE(t.highest, 1.0 + 2e-3);
}

TEST(ForkMotion, LowersToTarget)
{
  ForkMotion motion(kLimits);
  motion.reset(1.0);
  EXPECT_TRUE(motion.set_target(0.1));
  EXPECT_NEAR(run(motion, 1.0, 8.0).position, 0.1, 1e-3);
}

TEST(ForkMotion, HoldsPositionAfterReset)
{
  ForkMotion motion(kLimits);
  motion.set_target(1.2);
  motion.reset(0.6);
  EXPECT_DOUBLE_EQ(run(motion, 0.6, 1.0).position, 0.6);
}

TEST(ForkMotion, IgnoresStaleCommandUntilItChanges)
{
  ForkMotion motion(kLimits);
  motion.reset(0.3, 1.0);
  EXPECT_FALSE(motion.set_target(1.0));
  EXPECT_DOUBLE_EQ(run(motion, 0.3, 1.0).position, 0.3);
  EXPECT_TRUE(motion.set_target(0.5));
  EXPECT_NEAR(run(motion, 0.3, 4.0).position, 0.5, 1e-3);
  EXPECT_TRUE(motion.set_target(1.0));
  EXPECT_DOUBLE_EQ(motion.target(), 1.0);
}

TEST(ForkMotion, ClampsTargetOutsideTravel)
{
  ForkMotion motion(kLimits);
  motion.reset(1.4);
  EXPECT_FALSE(motion.set_target(9.0));
  EXPECT_DOUBLE_EQ(motion.target(), kLimits.max_position);
  EXPECT_LE(run(motion, 1.4, 5.0).highest, kLimits.max_position + 2e-3);
  EXPECT_FALSE(motion.set_target(-9.0));
  EXPECT_DOUBLE_EQ(motion.target(), kLimits.min_position);
}

TEST(ForkMotion, IgnoresNonFiniteTarget)
{
  ForkMotion motion(kLimits);
  motion.reset(0.5);
  EXPECT_FALSE(motion.set_target(kNan));
  EXPECT_FALSE(motion.set_target(std::numeric_limits<double>::infinity()));
  EXPECT_DOUBLE_EQ(motion.target(), 0.5);
}

TEST(ForkMotion, StopsOnBadFeedbackOrTime)
{
  ForkMotion motion(kLimits);
  motion.reset(0.0);
  motion.set_target(1.0);
  run(motion, 0.0, 1.0);
  EXPECT_DOUBLE_EQ(motion.update(kNan, kDt), 0.0);
  run(motion, 0.0, 1.0);
  EXPECT_DOUBLE_EQ(motion.update(0.2, -kDt), 0.0);
  EXPECT_DOUBLE_EQ(motion.update(0.2, kNan), 0.0);
}

TEST(ForkMotion, KeepsSpeedWhenTimeRepeats)
{
  ForkMotion motion(kLimits);
  motion.reset(0.0);
  motion.set_target(1.0);
  run(motion, 0.0, 0.3);
  const double before = motion.update(0.02, kDt);
  ASSERT_GT(before, 0.0);
  EXPECT_DOUBLE_EQ(motion.update(0.02, 0.0), before);
  EXPECT_GE(motion.update(0.02, kDt), before);
}

TEST(ForkMotion, RejectsInvalidLimits)
{
  EXPECT_THROW(ForkMotion({1.0, 0.0, 0.2, 0.4}), std::invalid_argument);
  EXPECT_THROW(ForkMotion({0.0, 1.0, 0.0, 0.4}), std::invalid_argument);
  EXPECT_THROW(ForkMotion({0.0, 1.0, 0.2, -1.0}), std::invalid_argument);
  EXPECT_THROW(ForkMotion({0.0, kNan, 0.2, 0.4}), std::invalid_argument);
}

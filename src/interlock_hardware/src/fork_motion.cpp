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

#include "interlock_hardware/fork_motion.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace interlock_hardware
{

namespace
{
constexpr double kGain = 8.0;  // 1/s, dominates only within a few millimetres of the target
}  // namespace

ForkMotion::ForkMotion(const ForkLimits & limits)
: limits_(limits), target_(limits.min_position)
{
  const bool finite = std::isfinite(limits.min_position) && std::isfinite(limits.max_position) &&
    std::isfinite(limits.max_velocity) && std::isfinite(limits.max_acceleration);
  if (!finite || limits.min_position >= limits.max_position ||
    limits.max_velocity <= 0.0 || limits.max_acceleration <= 0.0)
  {
    throw std::invalid_argument("fork limits must be finite, ordered and positive");
  }
}

void ForkMotion::reset(double position, double stale_command)
{
  stale_command_ = stale_command;
  velocity_ = 0.0;
  if (std::isfinite(position)) {
    target_ = std::clamp(position, limits_.min_position, limits_.max_position);
  }
}

bool ForkMotion::set_target(double target)
{
  if (!std::isfinite(target) || target == stale_command_) {
    return false;
  }
  stale_command_ = std::numeric_limits<double>::quiet_NaN();
  target_ = std::clamp(target, limits_.min_position, limits_.max_position);
  return target_ == target;
}

double ForkMotion::update(double position, double dt)
{
  if (!std::isfinite(position) || !(dt >= 0.0)) {
    velocity_ = 0.0;
    return velocity_;
  }
  const double error = target_ - position;
  // Fastest speed from which the fork can still stop at the target.
  const double stopping = std::sqrt(2.0 * limits_.max_acceleration * std::abs(error));
  const double speed = std::min({limits_.max_velocity, stopping, kGain * std::abs(error)});
  const double wanted = std::copysign(speed, error);
  const double step = limits_.max_acceleration * dt;
  velocity_ = std::clamp(wanted, velocity_ - step, velocity_ + step);
  return velocity_;
}

}  // namespace interlock_hardware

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

#ifndef INTERLOCK_HARDWARE__FORK_MOTION_HPP_
#define INTERLOCK_HARDWARE__FORK_MOTION_HPP_

#include <limits>

namespace interlock_hardware
{

struct ForkLimits
{
  double min_position;      // m
  double max_position;      // m
  double max_velocity;      // m/s
  double max_acceleration;  // m/s^2
};

/// Turns a target height into a bounded lift velocity, like a hydraulic valve driver.
/// Contains no ROS or simulator types so the limits can be unit tested directly.
class ForkMotion
{
public:
  /// Throws std::invalid_argument if the limits are not finite and consistent.
  explicit ForkMotion(const ForkLimits & limits);

  /// Start from rest, holding the current position. stale_command is the command already
  /// present, if any: it is ignored until a different one arrives, because controllers keep
  /// repeating their last command and a restart must not resume an interrupted lift.
  void reset(double position, double stale_command = std::numeric_limits<double>::quiet_NaN());

  /// Set the target height. Non-finite and stale targets are ignored; others are clamped
  /// to the travel.
  /// Returns false if the target was ignored or clamped.
  bool set_target(double target);

  /// Velocity to apply over the next dt seconds, given the measured position.
  /// A dt of zero keeps the current velocity. Returns zero, and stops, for a non-finite
  /// position or a negative or non-finite dt.
  double update(double position, double dt);

  double target() const {return target_;}

private:
  ForkLimits limits_;
  double target_;
  double velocity_{0.0};
  double stale_command_{std::numeric_limits<double>::quiet_NaN()};
};

}  // namespace interlock_hardware

#endif  // INTERLOCK_HARDWARE__FORK_MOTION_HPP_

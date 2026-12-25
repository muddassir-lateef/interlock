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

#ifndef INTERLOCK_ENVELOPE__GEOMETRY_HPP_
#define INTERLOCK_ENVELOPE__GEOMETRY_HPP_

#include <vector>

namespace interlock_envelope
{

struct Point
{
  double x;
  double y;
};

struct Pose
{
  double x;
  double y;
  double yaw;
};

/// Vertices in order, without repeating the first one.
using Polygon = std::vector<Point>;

/// Move a polygon given in the robot frame to where the robot is.
Polygon to_world(const Polygon & polygon, const Pose & pose);

/// True if the point is inside the polygon.
bool contains(const Polygon & polygon, const Point & point);

/// True if the polygons touch, cross, or one is inside the other.
bool overlap(const Polygon & a, const Polygon & b);

/// Pose after driving at a constant speed and turn rate for a time.
Pose advance(const Pose & pose, double speed, double turn_rate, double seconds);

}  // namespace interlock_envelope

#endif  // INTERLOCK_ENVELOPE__GEOMETRY_HPP_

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

#include "interlock_envelope/geometry.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace interlock_envelope
{

namespace
{
double cross(const Point & o, const Point & a, const Point & b)
{
  return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

// For a point already known to be on the line through a and b.
bool within(const Point & a, const Point & b, const Point & p)
{
  return p.x >= std::min(a.x, b.x) && p.x <= std::max(a.x, b.x) &&
         p.y >= std::min(a.y, b.y) && p.y <= std::max(a.y, b.y);
}

bool segments_meet(const Point & a, const Point & b, const Point & c, const Point & d)
{
  const double c1 = cross(a, b, c);
  const double c2 = cross(a, b, d);
  const double c3 = cross(c, d, a);
  const double c4 = cross(c, d, b);
  if (((c1 > 0) != (c2 > 0)) && ((c3 > 0) != (c4 > 0)) &&
    c1 != 0 && c2 != 0 && c3 != 0 && c4 != 0)
  {
    return true;
  }
  return (c1 == 0 && within(a, b, c)) || (c2 == 0 && within(a, b, d)) ||
         (c3 == 0 && within(c, d, a)) || (c4 == 0 && within(c, d, b));
}
}  // namespace

Polygon to_world(const Polygon & polygon, const Pose & pose)
{
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  Polygon moved;
  moved.reserve(polygon.size());
  for (const auto & p : polygon) {
    moved.push_back({pose.x + c * p.x - s * p.y, pose.y + s * p.x + c * p.y});
  }
  return moved;
}

bool contains(const Polygon & polygon, const Point & point)
{
  bool inside = false;
  for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const auto & a = polygon[i];
    const auto & b = polygon[j];
    if ((a.y > point.y) != (b.y > point.y) &&
      point.x < (b.x - a.x) * (point.y - a.y) / (b.y - a.y) + a.x)
    {
      inside = !inside;
    }
  }
  return inside;
}

bool overlap(const Polygon & a, const Polygon & b)
{
  if (a.empty() || b.empty()) {
    return false;
  }
  for (std::size_t i = 0; i < a.size(); ++i) {
    for (std::size_t j = 0; j < b.size(); ++j) {
      if (segments_meet(a[i], a[(i + 1) % a.size()], b[j], b[(j + 1) % b.size()])) {
        return true;
      }
    }
  }
  return contains(a, b[0]) || contains(b, a[0]);
}

Pose advance(const Pose & pose, double speed, double turn_rate, double seconds)
{
  const double turn = turn_rate * seconds;
  if (std::abs(turn) < 1e-6) {
    return {
      pose.x + speed * seconds * std::cos(pose.yaw),
      pose.y + speed * seconds * std::sin(pose.yaw), pose.yaw};
  }
  const double radius = speed / turn_rate;
  return {
    pose.x + radius * (std::sin(pose.yaw + turn) - std::sin(pose.yaw)),
    pose.y - radius * (std::cos(pose.yaw + turn) - std::cos(pose.yaw)), pose.yaw + turn};
}

}  // namespace interlock_envelope

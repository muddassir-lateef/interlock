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

#include "interlock_arbiter/state_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "tf2/exceptions.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace interlock_arbiter
{

namespace
{
constexpr char kBase[] = "base_footprint";
constexpr char kFork[] = "fork_link";
constexpr double kGravity = 9.8;
constexpr double kForceFilterTime = 0.15;  // s
// Localization stamps its transform ahead of time by up to this much.
constexpr double kTransformAhead = 0.6;  // s
}  // namespace

StateEstimator::StateEstimator(rclcpp::Node & node)
: node_(node), latest_now_(node.now()),
  max_age_(rclcpp::Duration::from_seconds(node.declare_parameter<double>("max_state_age"))),
  carriage_mass_(node.declare_parameter<double>("carriage_mass")),
  tine_length_(node.declare_parameter<double>("tine_length")),
  pallet_length_(node.declare_parameter<double>("pallet_length")),
  rear_edge_(0.0), half_width_(0.0),
  pallets_(node.declare_parameter<std::vector<std::string>>(
      "pallets", std::vector<std::string>{})),
  buffer_(node.get_clock()), listener_(buffer_)
{
  const auto footprint = node.get_parameter("footprint").as_double_array();
  for (std::size_t i = 0; i + 1 < footprint.size(); i += 2) {
    rear_edge_ = std::min(rear_edge_, footprint[i]);
    half_width_ = std::max(half_width_, std::abs(footprint[i + 1]));
  }
  odometry_sub_ = node.create_subscription<nav_msgs::msg::Odometry>(
    "odom", rclcpp::QoS(1), [this](const nav_msgs::msg::Odometry & m) {odometry_ = m;});
  joints_sub_ = node.create_subscription<sensor_msgs::msg::JointState>(
    "joint_states", rclcpp::QoS(1), [this](const sensor_msgs::msg::JointState & m) {
      on_joints(m);
    });
  scan_sub_ = node.create_subscription<sensor_msgs::msg::LaserScan>(
    "scan_rear", rclcpp::SensorDataQoS().keep_last(1),
    [this](const sensor_msgs::msg::LaserScan & m) {scan_ = m;});
}

void StateEstimator::on_joints(const sensor_msgs::msg::JointState & message)
{
  const auto it = std::find(message.name.begin(), message.name.end(), "fork_joint");
  const auto i = static_cast<std::size_t>(it - message.name.begin());
  if (it == message.name.end() || i >= message.position.size() ||
    i >= message.velocity.size() || i >= message.effort.size())
  {
    return;
  }
  const rclcpp::Time stamp(message.header.stamp, node_.get_clock()->get_clock_type());
  joint_position_ = message.position[i];
  joint_velocity_ = message.velocity[i];
  const double force = std::abs(message.effort[i]);
  if (!std::isfinite(force)) {
    lift_force_.reset();
  } else if (!lift_force_ || !joint_stamp_ || !fresh(*joint_stamp_)) {
    lift_force_ = force;
  } else {
    const double dt = std::max(0.0, (stamp - *joint_stamp_).seconds());
    *lift_force_ += (force - *lift_force_) * dt / (dt + kForceFilterTime);
  }
  joint_stamp_ = stamp;
}

void StateEstimator::check_clock()
{
  const auto now = node_.now();
  if (now < latest_now_) {
    RCLCPP_WARN(
      node_.get_logger(), "Clock went back by %.3f s, discarding all state",
      (latest_now_ - now).seconds());
    odometry_.reset();
    scan_.reset();
    joint_stamp_.reset();
    lift_force_.reset();
    buffer_.clear();
  }
  latest_now_ = now;
}

bool StateEstimator::fresh(const rclcpp::Time & stamp, double future_tolerance) const
{
  const auto age = node_.now() - stamp;
  return age <= max_age_ && age.seconds() >= -future_tolerance;
}

std::optional<geometry_msgs::msg::TransformStamped> StateEstimator::transform(
  const std::string & target, const std::string & source) const
{
  try {
    const auto t = buffer_.lookupTransform(target, source, tf2::TimePointZero);
    // A zero stamp means that every transform involved is static.
    const rclcpp::Time stamp(t.header.stamp, node_.get_clock()->get_clock_type());
    if (stamp.nanoseconds() == 0 || fresh(stamp, kTransformAhead)) {
      return t;
    }
  } catch (const tf2::TransformException &) {
  }
  return std::nullopt;
}

std::optional<double> StateEstimator::fork_joint() const
{
  if (!joint_stamp_ || !fresh(*joint_stamp_)) {
    return std::nullopt;
  }
  return joint_position_;
}

std::optional<double> StateEstimator::rear_clearance() const
{
  if (!scan_ || scan_->ranges.empty() ||
    !fresh(rclcpp::Time(scan_->header.stamp, node_.get_clock()->get_clock_type())))
  {
    return std::nullopt;
  }
  const auto mount = transform(kBase, scan_->header.frame_id);
  if (!mount) {
    return std::nullopt;
  }
  const double yaw = tf2::getYaw(mount->transform.rotation);
  const auto & origin = mount->transform.translation;
  double clearance = scan_->range_max;
  for (std::size_t i = 0; i < scan_->ranges.size(); ++i) {
    const double range = scan_->ranges[i];
    if (std::isnan(range)) {
      return std::nullopt;
    }
    if (range > scan_->range_max) {
      continue;  // nothing seen
    }
    const double angle = yaw + scan_->angle_min + static_cast<double>(i) * scan_->angle_increment;
    const double x = origin.x + range * std::cos(angle);
    const double y = origin.y + range * std::sin(angle);
    if (x < rear_edge_ && std::abs(y) < half_width_) {
      clearance = std::min(clearance, rear_edge_ - x);
    }
  }
  return clearance;
}

std::optional<interlock_envelope::PalletAtFork> StateEstimator::pallet() const
{
  interlock_envelope::PalletAtFork nearest{false, 0.0, 0.0};
  double best = std::numeric_limits<double>::infinity();
  for (const auto & name : pallets_) {
    const auto t = transform(kFork, name);
    if (!t) {
      return std::nullopt;
    }
    const auto & p = t->transform.translation;  // centre of the pallet's underside
    const bool under = p.x > 0.0 && p.x - pallet_length_ / 2 < tine_length_ &&
      std::abs(p.y) < 0.8 && p.z > -0.25 && p.z < 0.05;
    if (under && p.x < best) {
      best = p.x;
      // A pallet turned by half a turn is the same to the fork.
      const double yaw = std::remainder(tf2::getYaw(t->transform.rotation), M_PI);
      nearest = {true, p.y, yaw};
    }
  }
  return nearest;
}

interlock_envelope::State StateEstimator::state() const
{
  interlock_envelope::State s;
  if (const auto fork = transform(kBase, kFork)) {
    s.fork_height = fork->transform.translation.z;
  }
  if (joint_stamp_ && fresh(*joint_stamp_)) {
    s.fork_speed = joint_velocity_;
    if (lift_force_) {
      s.load_mass = std::max(0.0, *lift_force_ / kGravity - carriage_mass_);
    }
  }
  if (odometry_ &&
    fresh(rclcpp::Time(odometry_->header.stamp, node_.get_clock()->get_clock_type())))
  {
    s.base_speed = odometry_->twist.twist.linear.x;
    s.base_turn_rate = odometry_->twist.twist.angular.z;
  }
  if (const auto base = transform("map", kBase)) {
    s.pose = interlock_envelope::Pose{
      base->transform.translation.x, base->transform.translation.y,
      tf2::getYaw(base->transform.rotation)};
  }
  s.rear_clearance = rear_clearance();
  s.pallet = pallet();
  return s;
}

}  // namespace interlock_arbiter

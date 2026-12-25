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

#ifndef INTERLOCK_ARBITER__STATE_ESTIMATOR_HPP_
#define INTERLOCK_ARBITER__STATE_ESTIMATOR_HPP_

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "interlock_envelope/envelope.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace interlock_arbiter
{

/// Collects what the envelope needs to know from TF, odometry, joint states and the rear
/// scanner. Anything missing or older than max_state_age is left empty.
class StateEstimator
{
public:
  explicit StateEstimator(rclcpp::Node & node);

  /// Forget everything if the clock has gone backwards, since old data would then look
  /// fresh. To be called before state() is used.
  void check_clock();

  interlock_envelope::State state() const;

  /// Fork joint position, if known.
  std::optional<double> fork_joint() const;

  /// The last fork joint position received, however old.
  double last_fork_joint() const {return joint_position_;}

private:
  bool fresh(const rclcpp::Time & stamp, double future_tolerance = 0.1) const;
  std::optional<geometry_msgs::msg::TransformStamped> transform(
    const std::string & target, const std::string & source) const;
  std::optional<double> rear_clearance() const;
  std::optional<interlock_envelope::PalletAtFork> pallet() const;
  void on_joints(const sensor_msgs::msg::JointState & message);

  rclcpp::Node & node_;
  rclcpp::Time latest_now_;
  rclcpp::Duration max_age_;
  double carriage_mass_;
  double tine_length_;
  double pallet_length_;
  double rear_edge_;
  double half_width_;
  std::vector<std::string> pallets_;

  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

  std::optional<nav_msgs::msg::Odometry> odometry_;
  std::optional<sensor_msgs::msg::LaserScan> scan_;
  std::optional<rclcpp::Time> joint_stamp_;
  double joint_position_{0.0};
  double joint_velocity_{0.0};
  std::optional<double> lift_force_;  // low-pass filtered
};

}  // namespace interlock_arbiter

#endif  // INTERLOCK_ARBITER__STATE_ESTIMATOR_HPP_

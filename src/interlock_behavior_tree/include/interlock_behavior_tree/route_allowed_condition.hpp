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

#ifndef INTERLOCK_BEHAVIOR_TREE__ROUTE_ALLOWED_CONDITION_HPP_
#define INTERLOCK_BEHAVIOR_TREE__ROUTE_ALLOWED_CONDITION_HPP_

#include <memory>
#include <string>

#include "behaviortree_cpp/condition_node.h"
#include "interlock_interfaces/srv/check_envelope.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

namespace interlock_behavior_tree
{

/// Succeeds while the envelope allows the rest of the current path. Asks the arbiter a few
/// times a second and keeps the answer in between. Fails if the arbiter stops answering.
class RouteAllowedCondition : public BT::ConditionNode
{
public:
  RouteAllowedCondition(const std::string & name, const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  using CheckEnvelope = interlock_interfaces::srv::CheckEnvelope;

  /// The path from the point nearest the robot onwards.
  nav_msgs::msg::Path remaining(const nav_msgs::msg::Path & path) const;

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Client<CheckEnvelope>::SharedPtr client_;
  rclcpp::Time last_check_{0, 0, RCL_ROS_TIME};
  int unanswered_{0};
  bool allowed_{true};
};

}  // namespace interlock_behavior_tree

#endif  // INTERLOCK_BEHAVIOR_TREE__ROUTE_ALLOWED_CONDITION_HPP_

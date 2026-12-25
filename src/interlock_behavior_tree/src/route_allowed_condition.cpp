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

#include "interlock_behavior_tree/route_allowed_condition.hpp"

#include <chrono>
#include <cmath>
#include <iterator>
#include <limits>
#include <memory>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_util/robot_utils.hpp"

namespace interlock_behavior_tree
{

namespace
{
constexpr double kInterval = 0.25;     // s between checks
constexpr int kMaxUnanswered = 3;
}  // namespace

RouteAllowedCondition::RouteAllowedCondition(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config),
  node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node")),
  tf_(config.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer"))
{
  group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  executor_.add_callback_group(group_, node_->get_node_base_interface());
  client_ = node_->create_client<CheckEnvelope>(
    "arbiter/check_envelope", rclcpp::ServicesQoS(), group_);
}

BT::PortsList RouteAllowedCondition::providedPorts()
{
  return {BT::InputPort<nav_msgs::msg::Path>("path", "Path being followed")};
}

nav_msgs::msg::Path RouteAllowedCondition::remaining(const nav_msgs::msg::Path & path) const
{
  geometry_msgs::msg::PoseStamped robot;
  if (!nav2_util::getCurrentPose(robot, *tf_, path.header.frame_id, "base_footprint", 0.1)) {
    return path;
  }
  auto nearest = path.poses.begin();
  double best = std::numeric_limits<double>::infinity();
  for (auto it = path.poses.begin(); it != path.poses.end(); ++it) {
    const double distance = std::hypot(
      it->pose.position.x - robot.pose.position.x, it->pose.position.y - robot.pose.position.y);
    if (distance < best) {
      best = distance;
      nearest = it;
    }
  }
  nav_msgs::msg::Path rest;
  rest.header = path.header;
  rest.poses.assign(nearest, path.poses.end());
  return rest;
}

BT::NodeStatus RouteAllowedCondition::tick()
{
  nav_msgs::msg::Path path;
  if (!getInput("path", path) || path.poses.empty()) {
    // Nothing planned yet, so nothing is being followed.
    allowed_ = true;
    return BT::NodeStatus::SUCCESS;
  }
  const auto now = node_->now();
  if (last_check_.nanoseconds() == 0 || now < last_check_ ||
    (now - last_check_).seconds() >= kInterval)
  {
    last_check_ = now;
    auto request = std::make_shared<CheckEnvelope::Request>();
    request->action.action_id = "route";
    request->action.type = interlock_interfaces::msg::ProposedAction::TYPE_NAVIGATE;
    request->fork_target = std::numeric_limits<double>::quiet_NaN();
    request->route = remaining(path);
    auto reply = client_->async_send_request(request);
    if (executor_.spin_until_future_complete(reply, std::chrono::milliseconds(200)) ==
      rclcpp::FutureReturnCode::SUCCESS)
    {
      unanswered_ = 0;
      allowed_ = reply.get()->verdict.decision ==
        interlock_interfaces::msg::EnvelopeVerdict::ALLOW;
    } else {
      client_->remove_pending_request(reply);
      if (++unanswered_ >= kMaxUnanswered) {
        allowed_ = false;
      }
    }
    if (!allowed_) {
      RCLCPP_WARN(node_->get_logger(), "The safety envelope no longer allows this route");
    }
  }
  return allowed_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

}  // namespace interlock_behavior_tree

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<interlock_behavior_tree::RouteAllowedCondition>("RouteAllowed");
}

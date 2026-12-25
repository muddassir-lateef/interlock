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

#include "interlock_arbiter/arbiter_node.hpp"

#include <chrono>
#include <cmath>
#include <stdexcept>

#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace interlock_arbiter
{

using interlock_envelope::Decision;
using interlock_envelope::Envelope;
using interlock_envelope::Polygon;
using interlock_envelope::Status;

namespace
{
Polygon to_polygon(const std::vector<double> & flat, const std::string & name)
{
  if (flat.size() % 2 != 0) {
    throw std::invalid_argument(name + " needs an even number of coordinates");
  }
  Polygon polygon;
  for (std::size_t i = 0; i < flat.size(); i += 2) {
    polygon.push_back({flat[i], flat[i + 1]});
  }
  return polygon;
}

/// Planners leave the orientation of intermediate poses unset, so the heading is taken from
/// the direction of travel. The goal is kept with its own heading as well.
std::vector<interlock_envelope::Pose> to_route(const nav_msgs::msg::Path & path)
{
  std::vector<interlock_envelope::Pose> route;
  const auto & poses = path.poses;
  for (std::size_t i = 0; i + 1 < poses.size(); ++i) {
    const auto & a = poses[i].pose.position;
    const auto & b = poses[i + 1].pose.position;
    if (a.x == b.x && a.y == b.y) {
      continue;
    }
    const double heading = std::atan2(b.y - a.y, b.x - a.x);
    route.push_back({a.x, a.y, heading});
    route.push_back({b.x, b.y, heading});
  }
  if (!poses.empty()) {
    const auto & goal = poses.back().pose;
    route.push_back({goal.position.x, goal.position.y, tf2::getYaw(goal.orientation)});
  }
  return route;
}

bool is_stop(const geometry_msgs::msg::TwistStamped & command)
{
  return command.twist.linear.x == 0.0 && command.twist.angular.z == 0.0;
}
}  // namespace

ArbiterNode::ArbiterNode()
: Node("arbiter")
{
  interlock_envelope::Limits limits;
  const auto limit = [this](const std::string & name) {
      return declare_parameter<double>("limits." + name);
    };
  limits.safe_transit_height = limit("safe_transit_height");
  limits.fork_position_tolerance = limit("fork_position_tolerance");
  limits.fork_stopped_speed = limit("fork_stopped_speed");
  limits.base_stopped_speed = limit("base_stopped_speed");
  limits.base_stopped_turn_rate = limit("base_stopped_turn_rate");
  limits.rated_capacity = limit("rated_capacity");
  limits.loaded_threshold = limit("loaded_threshold");
  limits.loaded_speed = limit("loaded_speed");
  limits.rear_margin = limit("rear_margin");
  limits.braking_deceleration = limit("braking_deceleration");
  limits.alignment_lateral = limit("alignment_lateral");
  limits.alignment_yaw = limit("alignment_yaw");
  limits.prediction_time = limit("prediction_time");
  loaded_speed_ = limits.loaded_speed;
  loaded_threshold_ = limits.loaded_threshold;

  const auto footprint = declare_parameter<std::vector<double>>("footprint");
  for (const auto & name :
    declare_parameter<std::vector<std::string>>("human_zones", std::vector<std::string>{}))
  {
    zones_.push_back({name, to_polygon(
          declare_parameter<std::vector<double>>("zone." + name), "zone " + name)});
  }
  limits_ = limits;
  footprint_ = to_polygon(footprint, "footprint");
  envelope_ = std::make_unique<Envelope>(limits_, footprint_, zones_);
  command_timeout_ =
    rclcpp::Duration::from_seconds(declare_parameter<double>("command_timeout"));
  estimator_ = std::make_unique<StateEstimator>(*this);
  const auto pallets = get_parameter("pallets").as_string_array();
  for (const auto & name : pallets) {
    pallet_masses_[name] = declare_parameter<double>("pallet_mass." + name);
  }

  velocity_pub_ = create_publisher<Twist>("cmd_vel", 1);
  fork_pub_ = create_publisher<ForkCommand>("fork_command", 1);
  verdict_pub_ = create_publisher<Verdict>("~/verdicts", 20);
  limit_pub_ = create_publisher<nav2_msgs::msg::SpeedLimit>("speed_limit", 1);
  velocity_sub_ = create_subscription<Twist>(
    "cmd_vel_proposed", 1, [this](const Twist & m) {on_velocity(m);});
  fork_sub_ = create_subscription<ForkCommand>(
    "fork_command_proposed", 1, [this](const ForkCommand & m) {on_fork(m);});
  presence_sub_ = create_subscription<geometry_msgs::msg::PolygonStamped>(
    "human_presence", rclcpp::QoS(1).reliable(),
    [this](const geometry_msgs::msg::PolygonStamped & m) {on_presence(m);});
  check_service_ = create_service<CheckEnvelope>(
    "~/check_envelope", [this](
      const CheckEnvelope::Request::SharedPtr request,
      CheckEnvelope::Response::SharedPtr response) {on_check(*request, *response);});
  halt_service_ = create_service<std_srvs::srv::SetBool>(
    "~/halt", [this](
      const std_srvs::srv::SetBool::Request::SharedPtr request,
      std_srvs::srv::SetBool::Response::SharedPtr response) {
      on_halt(request->data);
      response->success = true;
    });
  timer_ = rclcpp::create_timer(
    this, get_clock(), std::chrono::milliseconds(20), [this]() {on_timer();});
}

void ArbiterNode::on_presence(const geometry_msgs::msg::PolygonStamped & message)
{
  auto zones = zones_;
  if (!message.polygon.points.empty()) {
    Polygon polygon;
    for (const auto & p : message.polygon.points) {
      polygon.push_back({p.x, p.y});
    }
    zones.push_back({"around a person", polygon});
  }
  try {
    if (message.header.frame_id != "map") {
      throw std::invalid_argument("human presence must be given in the map frame");
    }
    envelope_ = std::make_unique<Envelope>(limits_, footprint_, zones);
    presence_fault_ = false;
  } catch (const std::invalid_argument & e) {
    // Someone is there but it is not clear where, so nothing may move.
    RCLCPP_ERROR(get_logger(), "Blocking all motion: %s", e.what());
    presence_fault_ = true;
    stop_base();
    hold_fork();
  }
}

ArbiterNode::Results ArbiterNode::check_velocity(const Twist & command) const
{
  if ((halted_ || presence_fault_) && !is_stop(command)) {
    return {{"E0", Status::Fail, halted_ ? "halted" : "human presence report is invalid"}};
  }
  const auto & t = command.twist;
  for (const double unused : {t.linear.y, t.linear.z, t.angular.x, t.angular.y}) {
    if (unused != 0.0) {
      return {{"E0", Status::Fail, "velocity command uses an axis the base does not have"}};
    }
  }
  return envelope_->check_motion(t.linear.x, t.angular.z, estimator_->state());
}

ArbiterNode::Results ArbiterNode::check_fork(double joint_target) const
{
  if (halted_ || presence_fault_) {
    return {{"E0", Status::Fail, halted_ ? "halted" : "human presence report is invalid"}};
  }
  const auto state = estimator_->state();
  const auto joint = estimator_->fork_joint();
  if (!joint || !state.fork_height) {
    return {{"E0", Status::Unknown, "fork position is missing or stale"}};
  }
  // The command is a joint position; the rules are about the height above the floor.
  return envelope_->check_fork(*state.fork_height + joint_target - *joint, state);
}

void ArbiterNode::on_velocity(const Twist & command)
{
  estimator_->check_clock();
  const auto results = check_velocity(command);
  if (Envelope::decide(results) == Decision::Allow) {
    velocity_pub_->publish(command);
    if (is_stop(command)) {
      velocity_.reset();
    } else {
      velocity_ = command;
      velocity_time_ = now();
    }
  } else {
    stop_base();
  }
  report("cmd_vel", results);
}

void ArbiterNode::on_fork(const ForkCommand & command)
{
  estimator_->check_clock();
  if (command.data.size() != 1) {
    report("fork", {{"E0", Status::Fail, "fork command needs exactly one value"}});
    hold_fork();
    return;
  }
  const auto results = check_fork(command.data[0]);
  if (Envelope::decide(results) == Decision::Allow) {
    fork_target_ = command.data[0];
    fork_pub_->publish(command);
  } else {
    hold_fork();
  }
  report("fork", results);
}

void ArbiterNode::on_timer()
{
  estimator_->check_clock();
  // State changes after a command was accepted, so accepted commands are checked again.
  if (velocity_) {
    const auto age = now() - velocity_time_;
    const auto results = check_velocity(*velocity_);
    if (Envelope::decide(results) != Decision::Allow) {
      stop_base();
      report("cmd_vel", results);
    } else if (age > command_timeout_ || age.nanoseconds() < 0) {
      stop_base();
    }
  }
  if (fork_target_) {
    const auto results = check_fork(*fork_target_);
    if (Envelope::decide(results) != Decision::Allow) {
      hold_fork();
      report("fork", results);
    }
  }
  if (ticks_++ % 25 == 0) {
    publish_speed_limit();
  }
}

void ArbiterNode::stop_base()
{
  Twist stop;
  stop.header.stamp = now();
  stop.header.frame_id = "base_footprint";
  velocity_pub_->publish(stop);
  velocity_.reset();
}

void ArbiterNode::hold_fork()
{
  // Only a fork that was being moved needs a new command to stop it. It had a known position
  // when it was allowed to move, and the last one is good enough to stop at.
  if (fork_target_) {
    ForkCommand hold;
    hold.data = {estimator_->last_fork_joint()};
    fork_pub_->publish(hold);
    fork_target_.reset();
  }
}

void ArbiterNode::on_halt(bool halt)
{
  halted_ = halt;
  RCLCPP_INFO(get_logger(), "%s", halted_ ? "Halted" : "Released");
  if (halted_) {
    stop_base();
    hold_fork();
  }
}

void ArbiterNode::publish_speed_limit()
{
  // Tells Nav2 to plan for the reduced speed, so that E5 is not reached in normal driving.
  // The rule is enforced here whether or not Nav2 listens.
  const auto state = estimator_->state();
  nav2_msgs::msg::SpeedLimit message;
  message.header.stamp = now();
  message.percentage = false;
  const bool loaded = !state.load_mass || *state.load_mass >= loaded_threshold_;
  message.speed_limit = loaded ? 0.9 * loaded_speed_ : 0.0;  // zero means no limit
  limit_pub_->publish(message);
}

void ArbiterNode::on_check(
  const CheckEnvelope::Request & request, CheckEnvelope::Response & response)
{
  estimator_->check_clock();
  interlock_envelope::Action action;
  action.type = static_cast<interlock_envelope::ActionType>(request.action.type);
  action.approved = request.approved;
  const auto mass = pallet_masses_.find(request.action.pallet_id);
  if (mass != pallet_masses_.end()) {
    action.pallet_mass = mass->second;
  }
  action.route = to_route(request.route);
  const auto state = estimator_->state();
  const auto joint = estimator_->fork_joint();
  if (std::isfinite(request.fork_target) && joint && state.fork_height) {
    action.fork_target = *state.fork_height + request.fork_target - *joint;
  }
  const auto results = envelope_->check_action(action, state);
  if (request.action.action_id == "route") {
    report("route", results);  // asked by the behavior tree while following a route
  }
  response.verdict = to_message(request.action.action_id, results);
  response.verdict.risk_tier = static_cast<uint8_t>(Envelope::tier(action.type));
}

ArbiterNode::Verdict ArbiterNode::to_message(
  const std::string & id, const Results & results) const
{
  Verdict verdict;
  verdict.stamp = now();
  verdict.action_id = id;
  verdict.decision = static_cast<uint8_t>(Envelope::decide(results));
  for (const auto & r : results) {
    auto & out = verdict.results.emplace_back();
    out.rule_id = r.rule_id;
    out.status = static_cast<uint8_t>(r.status);
    out.measured = r.measured;
    out.limit = r.limit;
    out.reason = r.reason;
    for (const auto & rule : Envelope::rules()) {
      if (rule.id == r.rule_id) {
        out.inputs = rule.inputs;
      }
    }
  }
  return verdict;
}

void ArbiterNode::report(const std::string & channel, const Results & results)
{
  // Commands arrive at 20 Hz, so report when the outcome changes, and repeat a rejection
  // at a low rate for as long as it goes on.
  const bool allowed = Envelope::decide(results) == Decision::Allow;
  std::string key = allowed ? "allowed" : "";
  std::string reason;
  for (const auto & r : results) {
    if (!allowed && r.status != Status::Pass && r.status != Status::NotApplicable) {
      key += r.rule_id;
      reason += (reason.empty() ? "" : "; ") + r.rule_id + ": " + r.reason;
    }
  }
  auto & last = last_report_[channel];
  const auto time = std::chrono::steady_clock::now();
  const bool repeat = !allowed && time - last.second > std::chrono::milliseconds(500);
  if (key == last.first && !repeat) {
    return;
  }
  last = {key, time};
  if (!allowed) {
    RCLCPP_WARN(get_logger(), "Blocked %s: %s", channel.c_str(), reason.c_str());
  }
  auto verdict = to_message(channel, results);
  verdict.risk_tier = static_cast<uint8_t>(
    channel == "fork" ? interlock_envelope::RiskTier::Actuate :
    interlock_envelope::RiskTier::Navigate);
  verdict_pub_->publish(verdict);
}

}  // namespace interlock_arbiter

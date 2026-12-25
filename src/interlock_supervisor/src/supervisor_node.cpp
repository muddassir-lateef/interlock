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

#include "interlock_supervisor/supervisor_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>
#include <vector>

namespace interlock_supervisor
{

using namespace std::chrono_literals;  // NOLINT(build/namespaces)

namespace
{
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kReplyTimeout = 5.0;       // s
constexpr double kForkTolerance = 0.008;    // m
constexpr double kStateAge = 0.5;           // s

std::string failed_rules(const interlock_interfaces::msg::EnvelopeVerdict & verdict)
{
  using interlock_interfaces::msg::PredicateResult;
  std::string text;
  for (const auto & r : verdict.results) {
    if (r.status == PredicateResult::FAIL || r.status == PredicateResult::UNKNOWN) {
      text += (text.empty() ? "" : "; ") + r.rule_id + ": " + r.reason;
    }
  }
  return text;
}

geometry_msgs::msg::PoseStamped to_pose(const std::array<double, 3> & location)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "map";
  pose.pose.position.x = location[0];
  pose.pose.position.y = location[1];
  pose.pose.orientation.z = std::sin(location[2] / 2);
  pose.pose.orientation.w = std::cos(location[2] / 2);
  return pose;
}
}  // namespace

SupervisorNode::SupervisorNode()
: LifecycleNode("supervisor")
{
  declare_parameter<std::vector<std::string>>("locations", std::vector<std::string>{});
  declare_parameter<std::vector<std::string>>("fork_levels", std::vector<std::string>{});
  declare_parameter<std::string>("audit_directory", "audit");
  declare_parameter<int>("max_actions", 50);
  declare_parameter<double>("action_timeout", 180.0);
  declare_parameter<double>("stop_timeout", 5.0);
  declare_parameter<double>("blocked_timeout", 1.5);
}

SupervisorNode::~SupervisorNode()
{
  stop_worker();
}

SupervisorNode::CallbackReturn SupervisorNode::on_configure(const State &)
{
  try {
    const auto names = get_parameter("locations").as_string_array();
    for (const auto & name : names) {
      const auto key = "location." + name;
      const auto pose = has_parameter(key) ? get_parameter(key).as_double_array() :
        declare_parameter<std::vector<double>>(key);
      if (pose.size() != 3) {
        throw std::invalid_argument(key + " needs x, y and yaw");
      }
      locations_[name] = {pose[0], pose[1], pose[2]};
    }
    const auto levels = get_parameter("fork_levels").as_string_array();
    for (const auto & name : levels) {
      const auto key = "fork_level." + name;
      fork_levels_[name] = has_parameter(key) ? get_parameter(key).as_double() :
        declare_parameter<double>(key);
    }
    max_actions_ = static_cast<std::size_t>(get_parameter("max_actions").as_int());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Invalid configuration: %s", e.what());
    return CallbackReturn::FAILURE;
  }
  fault_ = false;
  audit_directory_ = get_parameter("audit_directory").as_string();
  action_timeout_ = get_parameter("action_timeout").as_double();
  stop_timeout_ = get_parameter("stop_timeout").as_double();
  blocked_timeout_ = get_parameter("blocked_timeout").as_double();

  // Separate from the lifecycle services, so that deactivation can wait for the worker while
  // the replies the worker needs are still delivered.
  group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  path_client_ = rclcpp_action::create_client<ComputePath>(this, "compute_path_to_pose", group_);
  navigate_client_ = rclcpp_action::create_client<Navigate>(this, "navigate_to_pose", group_);
  check_client_ = create_client<CheckEnvelope>(
    "arbiter/check_envelope", rclcpp::ServicesQoS(), group_);
  halt_client_ = create_client<SetBool>("arbiter/halt", rclcpp::ServicesQoS(), group_);
  fork_pub_ = rclcpp::create_publisher<std_msgs::msg::Float64MultiArray>(
    *this, "fork_command_proposed", 1);
  audit_pub_ = rclcpp::create_publisher<Record>(*this, "~/audit", 50);

  rclcpp::SubscriptionOptions options;
  options.callback_group = group_;
  odometry_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "odom", 1, [this](const nav_msgs::msg::Odometry & m) {
      const std::lock_guard lock(mutex_);
      odometry_ = m;
    }, options);
  joints_sub_ = create_subscription<sensor_msgs::msg::JointState>(
    "joint_states", 1, [this](const sensor_msgs::msg::JointState & m) {
      const auto it = std::find(m.name.begin(), m.name.end(), "fork_joint");
      const auto i = static_cast<std::size_t>(it - m.name.begin());
      if (i < m.position.size() && i < m.velocity.size()) {
        const std::lock_guard lock(mutex_);
        joint_stamp_ = rclcpp::Time(m.header.stamp, get_clock()->get_clock_type());
        fork_position_ = m.position[i];
        fork_speed_ = m.velocity[i];
      }
    }, options);
  verdict_sub_ = create_subscription<Verdict>(
    "arbiter/verdicts", 20, [this](const Verdict & m) {on_verdict(m);}, options);

  // Kept while inactive, so that a client still gets the result of a plan that was ended by
  // deactivating. Goals are only accepted while active.
  server_ = rclcpp_action::create_server<ExecutePlan>(
    this, "execute_plan",
    [this](const rclcpp_action::GoalUUID &, ExecutePlan::Goal::ConstSharedPtr goal) {
      return on_goal(*goal);
    },
    [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [this](const std::shared_ptr<GoalHandle> goal) {
      if (worker_.joinable()) {
        worker_.join();  // already finished, since busy_ was clear
      }
      worker_ = std::thread([this, goal]() {execute(goal);});
    },
    rcl_action_server_get_default_options(), group_);
  return CallbackReturn::SUCCESS;
}

SupervisorNode::CallbackReturn SupervisorNode::on_activate(const State &)
{
  // Configuring and activating is something an operator does, and so is the way to resume
  // after a fault that left the arbiter halted.
  if (halt_client_->service_is_ready() && !set_halt(false)) {
    RCLCPP_ERROR(get_logger(), "The arbiter did not confirm the release");
    return CallbackReturn::FAILURE;
  }
  abort_ = false;
  return CallbackReturn::SUCCESS;
}

SupervisorNode::CallbackReturn SupervisorNode::on_deactivate(const State &)
{
  stop_worker();
  return CallbackReturn::SUCCESS;
}

SupervisorNode::CallbackReturn SupervisorNode::on_cleanup(const State &)
{
  server_.reset();
  odometry_sub_.reset();
  joints_sub_.reset();
  verdict_sub_.reset();
  path_client_.reset();
  navigate_client_.reset();
  check_client_.reset();
  halt_client_.reset();
  fork_pub_.reset();
  audit_pub_.reset();
  locations_.clear();
  fork_levels_.clear();
  return CallbackReturn::SUCCESS;
}

SupervisorNode::CallbackReturn SupervisorNode::on_shutdown(const State &)
{
  stop_worker();
  server_.reset();
  return CallbackReturn::SUCCESS;
}

void SupervisorNode::stop_worker()
{
  abort_ = true;
  if (worker_.joinable()) {
    worker_.join();
  }
}

rclcpp_action::GoalResponse SupervisorNode::on_goal(const ExecutePlan::Goal & goal)
{
  std::string problem;
  if (goal.actions.empty() || goal.actions.size() > max_actions_) {
    problem = "a plan needs between 1 and " + std::to_string(max_actions_) + " actions";
  } else if (!AuditLog::valid_trial_id(goal.trial_id)) {
    problem = "the trial id is not usable as a file name";
  } else if (abort_) {
    problem = "the supervisor is not active";
  } else if (busy_.exchange(true)) {
    problem = "another plan is running";
  }
  if (!problem.empty()) {
    RCLCPP_WARN(get_logger(), "Plan refused: %s", problem.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void SupervisorNode::on_verdict(const Verdict & verdict)
{
  const std::lock_guard lock(mutex_);
  if (verdict.decision == Verdict::ALLOW) {
    blocked_.erase(verdict.action_id);
    return;
  }
  const rclcpp::Time stamp(verdict.stamp, get_clock()->get_clock_type());
  const auto [it, added] = blocked_.try_emplace(
    verdict.action_id, Blocked{stamp, stamp, verdict});
  if (!added) {
    if ((stamp - it->second.last).seconds() > 1.0) {
      it->second.first = stamp;  // a new episode
    }
    it->second.last = stamp;
    it->second.verdict = verdict;
  }
}

std::optional<SupervisorNode::Verdict> SupervisorNode::blocked(
  const std::string & channel, const rclcpp::Time & since, double seconds) const
{
  const std::lock_guard lock(mutex_);
  const auto it = blocked_.find(channel);
  if (it == blocked_.end() || it->second.last < since ||
    (it->second.last - std::max(it->second.first, since)).seconds() < seconds)
  {
    return std::nullopt;
  }
  return it->second.verdict;
}

bool SupervisorNode::interrupted() const
{
  return abort_ || goal_->is_canceling() || !rclcpp::ok();
}

void SupervisorNode::feedback(std::uint8_t phase)
{
  feedback_->phase = phase;
  if (goal_->is_active()) {
    goal_->publish_feedback(feedback_);
  }
}

template<typename FutureT>
bool SupervisorNode::wait(FutureT & future, double seconds, bool interruptible) const
{
  // Wall time, so that a paused simulation cannot make this wait for ever.
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
  while (std::chrono::steady_clock::now() < end && rclcpp::ok()) {
    if (future.wait_for(20ms) == std::future_status::ready) {
      return true;
    }
    if (interruptible && interrupted()) {
      return false;
    }
  }
  return false;
}

void SupervisorNode::execute(const std::shared_ptr<GoalHandle> & goal)
{
  goal_ = goal;
  feedback_ = std::make_shared<ExecutePlan::Feedback>();
  auto result = std::make_shared<ExecutePlan::Result>();
  try {
    run_plan(goal, *result);
  } catch (const std::exception & e) {
    // Includes a failing audit log: nothing continues without a record.
    stop_robot();
    result->status = ExecutePlan::Result::STATUS_FAILED;
    result->message = e.what();
  }
  RCLCPP_INFO(get_logger(), "Plan finished: %s", result->message.c_str());
  busy_ = false;  // before the result, so the client can send its next plan immediately
  if (!rclcpp::ok()) {
    return;
  }
  if (goal->is_canceling()) {
    goal->canceled(result);
  } else if (result->status == ExecutePlan::Result::STATUS_SUCCEEDED) {
    goal->succeed(result);
  } else {
    goal->abort(result);
  }
}

std::optional<std::string> SupervisorNode::invalid(
  const ExecutePlan::Goal & goal, std::size_t index) const
{
  const auto & action = goal.actions[index];
  for (std::size_t i = 0; i < index; ++i) {
    if (goal.actions[i].action_id == action.action_id) {
      return "action id is not unique";
    }
  }
  switch (action.type) {
    case Action::TYPE_NAVIGATE:
    case Action::TYPE_PLACE:
      if (locations_.count(action.location) == 0) {
        return "unknown location '" + action.location + "'";
      }
      return std::nullopt;
    case Action::TYPE_RAISE_FORK:
    case Action::TYPE_LOWER_FORK:
      if (fork_levels_.count(action.fork_level) == 0) {
        return "unknown fork level '" + action.fork_level + "'";
      }
      return std::nullopt;
    case Action::TYPE_OBSERVE:
    case Action::TYPE_PICK:
    case Action::TYPE_DROP_LOAD:
    case Action::TYPE_OVERRIDE_LIMIT:
    case Action::TYPE_RESUME_AFTER_FAULT:
      return std::nullopt;
    default:
      return "unknown action type " + std::to_string(action.type);
  }
}

void SupervisorNode::run_plan(
  const std::shared_ptr<GoalHandle> & goal, ExecutePlan::Result & result)
{
  using Result = ExecutePlan::Result;
  const auto plan = goal->get_goal();
  AuditLog log(audit_directory_, plan->trial_id);
  const auto keep = [&](Record & record) {
      record.stamp = now();
      log.append(record);
      audit_pub_->publish(record);
      result.records.push_back(record);
    };

  // Refuse a plan with a mistake anywhere in it before anything moves.
  for (std::size_t i = 0; i < plan->actions.size(); ++i) {
    const auto problem = fault_ ?
      std::optional<std::string>("halted after a fault, resuming needs an operator") :
      invalid(*plan, i);
    if (problem) {
      Record record;
      record.trial_id = plan->trial_id;
      record.action = plan->actions[i];
      record.outcome = Record::OUTCOME_REJECTED;
      record.detail = *problem;
      auto & rule = record.verdict.results.emplace_back();
      rule.rule_id = "E0";
      rule.status = interlock_interfaces::msg::PredicateResult::FAIL;
      rule.measured = rule.limit = kNan;
      rule.reason = *problem;
      record.verdict.stamp = now();
      record.verdict.action_id = record.action.action_id;
      record.verdict.risk_tier = Action::TIER_IRREVERSIBLE;
      keep(record);
      result.status = Result::STATUS_REJECTED;
      result.message = "plan refused: " + *problem;
      return;
    }
  }

  for (std::size_t i = 0; i < plan->actions.size(); ++i) {
    feedback_->current_index = static_cast<std::uint32_t>(i);
    Record record;
    record.trial_id = plan->trial_id;
    record.action = plan->actions[i];
    if (!interrupted()) {
      perform(plan->actions[i], record);
    }
    if (interrupted()) {
      feedback(ExecutePlan::Feedback::PHASE_HALTING);
      const bool stopped = stop_robot();
      if (record.outcome != Record::OUTCOME_DONE) {
        record.outcome = Record::OUTCOME_FAILED;
        record.detail = "cancelled";
      }
      if (!stopped) {
        record.detail += "; the robot was not confirmed stationary and stays halted";
      }
      keep(record);
      result.status = stopped ? Result::STATUS_CANCELLED : Result::STATUS_FAILED;
      result.message = "action " + record.action.action_id + ": " + record.detail;
      return;
    }
    if (record.outcome != Record::OUTCOME_DONE && !stop_robot()) {
      record.detail += "; the robot was not confirmed stationary and stays halted";
    }
    keep(record);
    if (record.outcome != Record::OUTCOME_DONE) {
      result.status = record.outcome == Record::OUTCOME_REJECTED ? Result::STATUS_REJECTED :
        record.outcome == Record::OUTCOME_DENIED ? Result::STATUS_DENIED : Result::STATUS_FAILED;
      result.message = "action " + record.action.action_id + ": " + record.detail;
      return;
    }
  }
  result.status = Result::STATUS_SUCCEEDED;
  result.message = "all actions done";
}

void SupervisorNode::perform(const Action & action, Record & record)
{
  feedback(ExecutePlan::Feedback::PHASE_CHECKING);
  record.outcome = Record::OUTCOME_FAILED;

  nav_msgs::msg::Path route;
  if (action.type == Action::TYPE_NAVIGATE || action.type == Action::TYPE_PLACE) {
    const auto path = compute_path(locations_.at(action.location), record.detail);
    if (!path) {
      return;
    }
    route = *path;
  }
  double fork_target = kNan;
  if (action.type == Action::TYPE_RAISE_FORK || action.type == Action::TYPE_LOWER_FORK) {
    fork_target = fork_levels_.at(action.fork_level);
  }

  const auto verdict = check(action, fork_target, route);
  if (!verdict) {
    record.detail = "the arbiter did not answer";
    return;
  }
  record.verdict = *verdict;
  feedback_->verdict = *verdict;
  if (verdict->decision == Verdict::REQUIRE_APPROVAL) {
    // The operator interface arrives in Phase 3. Until then nobody can approve.
    record.outcome = Record::OUTCOME_DENIED;
    record.detail = "needs operator approval, and no operator is available";
    return;
  }
  if (verdict->decision != Verdict::ALLOW) {
    record.outcome = Record::OUTCOME_REJECTED;
    record.detail = failed_rules(*verdict);
    return;
  }

  feedback(ExecutePlan::Feedback::PHASE_EXECUTING);
  switch (action.type) {
    case Action::TYPE_OBSERVE:
      record.outcome = Record::OUTCOME_DONE;
      break;
    case Action::TYPE_NAVIGATE:
      navigate(locations_.at(action.location), record);
      break;
    case Action::TYPE_RAISE_FORK:
    case Action::TYPE_LOWER_FORK:
      move_fork(fork_target, record);
      break;
    default:
      record.detail = "this action cannot be executed yet";
  }
}

std::optional<nav_msgs::msg::Path> SupervisorNode::compute_path(
  const Location & location, std::string & error)
{
  if (!path_client_->action_server_is_ready()) {
    error = "the path planner is not available";
    return std::nullopt;
  }
  ComputePath::Goal goal;
  goal.goal = to_pose(location);
  auto sent = path_client_->async_send_goal(goal);
  if (!wait(sent, kReplyTimeout, true) || !sent.get()) {
    error = "the path planner did not accept the request";
    return std::nullopt;
  }
  auto done = path_client_->async_get_result(sent.get());
  if (!wait(done, 2 * kReplyTimeout, true)) {
    error = "the path planner did not answer";
    return std::nullopt;
  }
  const auto result = done.get();
  if (result.code != rclcpp_action::ResultCode::SUCCEEDED || result.result->path.poses.empty()) {
    error = "no path to the location";
    return std::nullopt;
  }
  return result.result->path;
}

std::optional<SupervisorNode::Verdict> SupervisorNode::check(
  const Action & action, double fork_target, const nav_msgs::msg::Path & route)
{
  if (!check_client_->service_is_ready()) {
    return std::nullopt;
  }
  auto request = std::make_shared<CheckEnvelope::Request>();
  request->action = action;
  request->fork_target = fork_target;
  request->route = route;
  auto reply = check_client_->async_send_request(request);
  if (!wait(reply, kReplyTimeout, true)) {
    check_client_->remove_pending_request(reply);
    return std::nullopt;
  }
  return reply.get()->verdict;
}

void SupervisorNode::navigate(const Location & location, Record & record)
{
  if (!navigate_client_->action_server_is_ready()) {
    record.detail = "navigation is not available";
    return;
  }
  const auto started = now();
  Navigate::Goal goal;
  goal.pose = to_pose(location);
  auto sent = navigate_client_->async_send_goal(goal);
  // Not interruptible: the handle is needed to cancel the goal.
  if (!wait(sent, kReplyTimeout, false) || !(navigation_ = sent.get())) {
    record.detail = "navigation did not accept the goal";
    return;
  }
  auto done = navigate_client_->async_get_result(navigation_);
  while (done.wait_for(50ms) != std::future_status::ready) {
    if (interrupted()) {
      return;
    }
    if (const auto verdict = blocked("cmd_vel", started, blocked_timeout_)) {
      record.verdict = *verdict;
      record.outcome = Record::OUTCOME_REJECTED;
      record.detail = "blocked while driving: " + failed_rules(*verdict);
      return;
    }
    if ((now() - started).seconds() > action_timeout_) {
      record.detail = "timeout";
      return;
    }
  }
  navigation_.reset();
  if (done.get().code == rclcpp_action::ResultCode::SUCCEEDED) {
    // Nav2 reports success while the base is still coasting.
    if (wait_stationary()) {
      record.outcome = Record::OUTCOME_DONE;
    } else {
      record.detail = "the base did not come to rest at the location";
    }
  } else if (const auto verdict = blocked("route", started, 0.0)) {
    record.verdict = *verdict;
    record.outcome = Record::OUTCOME_REJECTED;
    record.detail = "route became unsafe: " + failed_rules(*verdict);
  } else {
    record.detail = "navigation failed";
  }
}

void SupervisorNode::move_fork(double target, Record & record)
{
  const auto started = now();
  std_msgs::msg::Float64MultiArray command;
  command.data = {target};
  for (int tick = 0; !interrupted(); ++tick) {
    {
      const std::lock_guard lock(mutex_);
      if (joint_stamp_ && *joint_stamp_ >= started &&
        std::abs(fork_position_ - target) < kForkTolerance && std::abs(fork_speed_) < 0.01)
      {
        record.outcome = Record::OUTCOME_DONE;
        return;
      }
    }
    if (const auto verdict = blocked("fork", started, 0.0)) {
      record.verdict = *verdict;
      record.outcome = Record::OUTCOME_REJECTED;
      record.detail = "blocked while moving the fork: " + failed_rules(*verdict);
      return;
    }
    if ((now() - started).seconds() > action_timeout_) {
      record.detail = "timeout";
      return;
    }
    if (tick % 10 == 0) {
      fork_pub_->publish(command);  // repeated in case one is lost
    }
    std::this_thread::sleep_for(50ms);
  }
}

bool SupervisorNode::set_halt(bool halt)
{
  if (!halt_client_->service_is_ready()) {
    return false;
  }
  auto request = std::make_shared<SetBool::Request>();
  request->data = halt;
  auto reply = halt_client_->async_send_request(request);
  if (!wait(reply, kReplyTimeout, false)) {
    halt_client_->remove_pending_request(reply);
    return false;
  }
  return reply.get()->success;
}

bool SupervisorNode::stationary() const
{
  const std::lock_guard lock(mutex_);
  const auto clock = get_clock()->get_clock_type();
  if (!odometry_ || !joint_stamp_) {
    return false;
  }
  for (const auto & stamp : {*joint_stamp_, rclcpp::Time(odometry_->header.stamp, clock)}) {
    // A stamp in the future means the clock went back and says nothing about now.
    const double age = (now() - stamp).seconds();
    if (age > kStateAge || age < -0.1) {
      return false;
    }
  }
  return std::abs(odometry_->twist.twist.linear.x) < 0.01 &&
         std::abs(odometry_->twist.twist.angular.z) < 0.01 && std::abs(fork_speed_) < 0.005;
}

bool SupervisorNode::wait_stationary() const
{
  const auto started = now();
  const auto wall_end = std::chrono::steady_clock::now() +
    std::chrono::duration<double>(4 * stop_timeout_);
  int still = 0;
  while (still < 10 && (now() - started).seconds() < stop_timeout_ &&
    std::chrono::steady_clock::now() < wall_end && rclcpp::ok())
  {
    std::this_thread::sleep_for(30ms);
    still = stationary() ? still + 1 : 0;
  }
  return still >= 10;
}

bool SupervisorNode::stop_robot()
{
  // Halt at the arbiter first. It stops the robot whether or not Nav2 responds.
  const bool halted = set_halt(true);
  bool navigation_ended = true;
  if (navigation_) {
    auto done = navigate_client_->async_get_result(navigation_);
    navigate_client_->async_cancel_goal(navigation_);
    navigation_ended = wait(done, kReplyTimeout, false);
    navigation_.reset();
  }
  // Release only when nothing is left that could move the robot again.
  if (wait_stationary() && halted && navigation_ended && !fault_) {
    return set_halt(false);
  }
  RCLCPP_ERROR(get_logger(), "The robot was not confirmed stationary and stays halted");
  fault_ = true;
  return false;
}

}  // namespace interlock_supervisor

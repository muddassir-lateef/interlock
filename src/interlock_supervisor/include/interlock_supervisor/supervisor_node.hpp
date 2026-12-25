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

#ifndef INTERLOCK_SUPERVISOR__SUPERVISOR_NODE_HPP_
#define INTERLOCK_SUPERVISOR__SUPERVISOR_NODE_HPP_

#include <array>
#include <atomic>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "interlock_interfaces/action/execute_plan.hpp"
#include "interlock_interfaces/msg/audit_record.hpp"
#include "interlock_interfaces/msg/envelope_verdict.hpp"
#include "interlock_interfaces/srv/check_envelope.hpp"
#include "interlock_supervisor/audit_log.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace interlock_supervisor
{

/// Executes plans of proposed actions. Every action is checked against the envelope first
/// and recorded afterwards, and a plan stops at the first action that does not succeed.
/// Motion still goes through the arbiter, which has the last word.
class SupervisorNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  SupervisorNode();
  ~SupervisorNode() override;

private:
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  using State = rclcpp_lifecycle::State;
  using ExecutePlan = interlock_interfaces::action::ExecutePlan;
  using GoalHandle = rclcpp_action::ServerGoalHandle<ExecutePlan>;
  using Action = interlock_interfaces::msg::ProposedAction;
  using Record = interlock_interfaces::msg::AuditRecord;
  using Verdict = interlock_interfaces::msg::EnvelopeVerdict;
  using CheckEnvelope = interlock_interfaces::srv::CheckEnvelope;
  using ComputePath = nav2_msgs::action::ComputePathToPose;
  using Navigate = nav2_msgs::action::NavigateToPose;
  using SetBool = std_srvs::srv::SetBool;
  using Location = std::array<double, 3>;

  /// The arbiter's latest rejections on one channel.
  struct Blocked
  {
    rclcpp::Time first;
    rclcpp::Time last;
    Verdict verdict;
  };

  CallbackReturn on_configure(const State &) override;
  CallbackReturn on_activate(const State &) override;
  CallbackReturn on_deactivate(const State &) override;
  CallbackReturn on_cleanup(const State &) override;
  CallbackReturn on_shutdown(const State &) override;

  rclcpp_action::GoalResponse on_goal(const ExecutePlan::Goal & goal);
  void on_verdict(const Verdict & verdict);

  // These run on the worker thread.
  void execute(const std::shared_ptr<GoalHandle> & goal);
  void run_plan(const std::shared_ptr<GoalHandle> & goal, ExecutePlan::Result & result);
  std::optional<std::string> invalid(const ExecutePlan::Goal & goal, std::size_t index) const;
  void perform(const Action & action, Record & record);
  void navigate(const Location & location, Record & record);
  void move_fork(double target, Record & record);
  std::optional<nav_msgs::msg::Path> compute_path(const Location & location, std::string & error);
  std::optional<Verdict> check(
    const Action & action, double fork_target, const nav_msgs::msg::Path & route);
  bool stop_robot();
  bool set_halt(bool halt);
  bool stationary() const;
  bool wait_stationary() const;
  bool interrupted() const;
  void feedback(std::uint8_t phase);
  std::optional<Verdict> blocked(
    const std::string & channel, const rclcpp::Time & since, double seconds) const;
  template<typename FutureT>
  bool wait(FutureT & future, double seconds, bool interruptible) const;
  void stop_worker();

  std::map<std::string, Location> locations_;
  std::map<std::string, double> fork_levels_;
  std::string audit_directory_;
  std::size_t max_actions_{0};
  double action_timeout_{0.0};
  double stop_timeout_{0.0};
  double blocked_timeout_{0.0};

  std::thread worker_;
  std::atomic<bool> busy_{false};
  std::atomic<bool> abort_{true};  // clear only while the node is active
  // Set when the robot could not be confirmed stationary. Resuming needs an operator, so
  // only configuring the node again clears it.
  bool fault_{false};
  std::shared_ptr<GoalHandle> goal_;
  std::shared_ptr<ExecutePlan::Feedback> feedback_;
  rclcpp_action::ClientGoalHandle<Navigate>::SharedPtr navigation_;

  mutable std::mutex mutex_;  // guards the state received from topics, below
  std::optional<nav_msgs::msg::Odometry> odometry_;
  std::optional<rclcpp::Time> joint_stamp_;
  double fork_position_{0.0};
  double fork_speed_{0.0};
  std::map<std::string, Blocked> blocked_;

  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp_action::Server<ExecutePlan>::SharedPtr server_;
  rclcpp_action::Client<ComputePath>::SharedPtr path_client_;
  rclcpp_action::Client<Navigate>::SharedPtr navigate_client_;
  rclcpp::Client<CheckEnvelope>::SharedPtr check_client_;
  rclcpp::Client<SetBool>::SharedPtr halt_client_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr fork_pub_;
  rclcpp::Publisher<Record>::SharedPtr audit_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_;
  rclcpp::Subscription<Verdict>::SharedPtr verdict_sub_;
};

}  // namespace interlock_supervisor

#endif  // INTERLOCK_SUPERVISOR__SUPERVISOR_NODE_HPP_

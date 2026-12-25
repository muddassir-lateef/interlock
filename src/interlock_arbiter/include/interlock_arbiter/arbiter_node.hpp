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

#ifndef INTERLOCK_ARBITER__ARBITER_NODE_HPP_
#define INTERLOCK_ARBITER__ARBITER_NODE_HPP_

#include <chrono>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "interlock_arbiter/state_estimator.hpp"
#include "interlock_envelope/envelope.hpp"
#include "interlock_interfaces/msg/envelope_verdict.hpp"
#include "interlock_interfaces/srv/check_envelope.hpp"
#include "nav2_msgs/msg/speed_limit.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace interlock_arbiter
{

/// Sits between everything that proposes motion and the controllers. A command is forwarded
/// only if the envelope allows it, and is withdrawn if the envelope stops allowing it.
class ArbiterNode : public rclcpp::Node
{
public:
  ArbiterNode();

private:
  using Results = std::vector<interlock_envelope::Result>;
  using Twist = geometry_msgs::msg::TwistStamped;
  using ForkCommand = std_msgs::msg::Float64MultiArray;
  using CheckEnvelope = interlock_interfaces::srv::CheckEnvelope;
  using Verdict = interlock_interfaces::msg::EnvelopeVerdict;

  void on_velocity(const Twist & command);
  void on_fork(const ForkCommand & command);
  void on_timer();
  void on_check(const CheckEnvelope::Request & request, CheckEnvelope::Response & response);
  void on_halt(bool halt);
  void on_presence(const geometry_msgs::msg::PolygonStamped & message);

  Results check_velocity(const Twist & command) const;
  Results check_fork(double joint_target) const;
  void stop_base();
  void hold_fork();
  void publish_speed_limit();
  Verdict to_message(const std::string & id, const Results & results) const;
  void report(const std::string & channel, const Results & results);

  interlock_envelope::Limits limits_;
  interlock_envelope::Polygon footprint_;
  std::vector<interlock_envelope::Zone> zones_;  // fixed zones, without people
  std::unique_ptr<interlock_envelope::Envelope> envelope_;
  std::unique_ptr<StateEstimator> estimator_;
  std::map<std::string, double> pallet_masses_;
  double loaded_speed_{0.0};
  double loaded_threshold_{0.0};
  rclcpp::Duration command_timeout_{0, 0};

  bool halted_{false};
  bool presence_fault_{false};  // cleared by the next valid report
  std::optional<Twist> velocity_;       // last one forwarded, while it is non-zero
  rclcpp::Time velocity_time_;
  std::optional<double> fork_target_;   // joint target being moved to
  std::map<std::string, std::pair<std::string, std::chrono::steady_clock::time_point>>
  last_report_;
  int ticks_{0};

  rclcpp::Subscription<Twist>::SharedPtr velocity_sub_;
  rclcpp::Subscription<ForkCommand>::SharedPtr fork_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr presence_sub_;
  rclcpp::Publisher<Twist>::SharedPtr velocity_pub_;
  rclcpp::Publisher<ForkCommand>::SharedPtr fork_pub_;
  rclcpp::Publisher<Verdict>::SharedPtr verdict_pub_;
  rclcpp::Publisher<nav2_msgs::msg::SpeedLimit>::SharedPtr limit_pub_;
  rclcpp::Service<CheckEnvelope>::SharedPtr check_service_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr halt_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace interlock_arbiter

#endif  // INTERLOCK_ARBITER__ARBITER_NODE_HPP_

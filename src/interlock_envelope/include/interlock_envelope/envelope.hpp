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

#ifndef INTERLOCK_ENVELOPE__ENVELOPE_HPP_
#define INTERLOCK_ENVELOPE__ENVELOPE_HPP_

#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "interlock_envelope/geometry.hpp"

namespace interlock_envelope
{

// Values match interlock_interfaces/PredicateResult.
enum class Status { NotApplicable = 0, Pass = 1, Fail = 2, Unknown = 3 };

// Values match interlock_interfaces/EnvelopeVerdict.
enum class Decision { Reject = 0, Allow = 1, RequireApproval = 2 };

// Values match the TIER constants of interlock_interfaces/ProposedAction.
enum class RiskTier { Observe = 0, Navigate = 1, Actuate = 2, Irreversible = 3 };

// Values match the TYPE constants of interlock_interfaces/ProposedAction.
enum class ActionType
{
  Unspecified = 0, Observe = 1, Navigate = 2, RaiseFork = 3, LowerFork = 4, Pick = 5, Place = 6,
  DropLoad = 7, OverrideLimit = 8, ResumeAfterFault = 9
};

struct Rule
{
  std::string id;
  std::string description;
  std::vector<std::string> inputs;  // TF frames and state that are read
};

struct Result
{
  std::string rule_id;
  Status status;
  std::string reason;
  double measured{std::numeric_limits<double>::quiet_NaN()};
  double limit{std::numeric_limits<double>::quiet_NaN()};
};

struct Limits
{
  double safe_transit_height{0.30};   // m, height of the tines above the floor
  double fork_position_tolerance{0.01};  // m, smaller changes are not actuation
  double fork_stopped_speed{0.01};    // m/s
  double base_stopped_speed{0.02};    // m/s
  double base_stopped_turn_rate{0.02};  // rad/s
  double rated_capacity{100.0};       // kg
  double loaded_threshold{8.0};       // kg on the fork that counts as carrying a load
  double loaded_speed{0.40};          // m/s
  double rear_margin{0.30};           // m, kept clear in addition to the braking distance
  double braking_deceleration{0.8};   // m/s^2
  double alignment_lateral{0.06};     // m
  double alignment_yaw{0.06};         // rad
  double prediction_time{1.5};        // s, how far ahead base motion is checked against zones
};

/// How the pallet nearest the fork sits relative to it.
struct PalletAtFork
{
  bool engaged;  // the tines are under the pallet
  double lateral;
  double yaw;
};

/// What is currently known. An empty value means missing or stale, which never passes a
/// rule that needs it.
struct State
{
  std::optional<double> fork_height;
  std::optional<double> fork_speed;
  std::optional<double> base_speed;
  std::optional<double> base_turn_rate;
  std::optional<double> load_mass;
  std::optional<double> rear_clearance;
  std::optional<Pose> pose;
  std::optional<PalletAtFork> pallet;
};

struct Zone
{
  std::string name;
  Polygon polygon;
};

struct Action
{
  ActionType type{ActionType::Unspecified};
  std::optional<double> fork_target;  // m, for RaiseFork and LowerFork
  std::optional<double> pallet_mass;  // kg, for Pick
  std::vector<Pose> route;            // for Navigate, Pick and Place
  bool approved{false};               // set by the operator, never by the planner
};

/// The safety envelope. Every check returns one result per rule it considered.
/// Stopping is always allowed: a zero velocity or an unchanged fork height fails no rule.
class Envelope
{
public:
  /// Throws std::invalid_argument for non-finite or non-positive limits, a footprint or
  /// zone with fewer than three vertices, or non-finite vertices.
  Envelope(const Limits & limits, const Polygon & footprint, const std::vector<Zone> & human_zones);

  static const std::vector<Rule> & rules();
  static RiskTier tier(ActionType type);

  /// Check one velocity command, as it passes through the control path.
  std::vector<Result> check_motion(double speed, double turn_rate, const State & state) const;

  /// Check one fork height command, as it passes through the control path.
  std::vector<Result> check_fork(double target, const State & state) const;

  /// Check a route, for example the remainder of a path being followed.
  std::vector<Result> check_route(const std::vector<Pose> & route, const State & state) const;

  /// Check a proposed action before it is dispatched.
  std::vector<Result> check_action(const Action & action, const State & state) const;

  static Decision decide(const std::vector<Result> & results);

private:
  Result transit_height(const State & state) const;           // E1
  Result base_stationary(const State & state) const;          // E2, for fork commands
  Result fork_stationary(const State & state) const;          // E2, for base commands
  Result capacity(const std::optional<double> & mass) const;  // E3
  Result human_zone(const std::vector<Pose> & poses, const State & state) const;  // E4
  Result loaded_speed(double speed, const State & state) const;     // E5
  Result rear_clear(double speed, const State & state) const;       // E6
  Result mast_alignment(const State & state) const;                 // E7

  Limits limits_;
  Polygon footprint_;
  std::vector<Zone> zones_;
};

}  // namespace interlock_envelope

#endif  // INTERLOCK_ENVELOPE__ENVELOPE_HPP_

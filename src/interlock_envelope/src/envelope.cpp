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

#include "interlock_envelope/envelope.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace interlock_envelope
{

namespace
{
constexpr double kZeroCommand = 1e-3;
constexpr double kZoneCheckSpacing = 0.1;  // s

std::string number(double value)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.2f", value);
  return text;
}

Result unknown(const std::string & id, const std::string & what)
{
  return {id, Status::Unknown, what + " is missing or stale"};
}

Result not_applicable(const std::string & id, const std::string & why)
{
  return {id, Status::NotApplicable, why};
}

/// Compare a measurement that is known with its upper limit.
Result at_most(
  const std::string & id, double measured, double limit,
  const std::string & what, const std::string & unit)
{
  // Written so that a NaN measurement fails.
  const bool ok = measured <= limit;
  return {
    id, ok ? Status::Pass : Status::Fail,
    what + " " + number(measured) + " " + unit + (ok ? " is within " : " exceeds ") +
    number(limit) + " " + unit, measured, limit};
}

bool finite(const Polygon & polygon)
{
  return std::all_of(
    polygon.begin(), polygon.end(),
    [](const Point & p) {return std::isfinite(p.x) && std::isfinite(p.y);});
}

bool finite(const Pose & pose)
{
  return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw);
}
}  // namespace

Envelope::Envelope(
  const Limits & limits, const Polygon & footprint, const std::vector<Zone> & human_zones)
: limits_(limits), footprint_(footprint), zones_(human_zones)
{
  for (const double value : {
      limits.safe_transit_height, limits.fork_position_tolerance, limits.fork_stopped_speed,
      limits.base_stopped_speed, limits.base_stopped_turn_rate, limits.rated_capacity,
      limits.loaded_threshold, limits.loaded_speed, limits.rear_margin,
      limits.braking_deceleration, limits.alignment_lateral, limits.alignment_yaw,
      limits.prediction_time})
  {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument("every envelope limit must be finite and positive");
    }
  }
  if (footprint.size() < 3 || !finite(footprint)) {
    throw std::invalid_argument("the footprint needs at least three finite vertices");
  }
  for (const auto & zone : human_zones) {
    if (zone.polygon.size() < 3 || !finite(zone.polygon)) {
      throw std::invalid_argument("zone " + zone.name + " needs at least three finite vertices");
    }
  }
}

const std::vector<Rule> & Envelope::rules()
{
  static const std::vector<Rule> all{
    {"E0", "Commands must be complete and finite", {}},
    {"E1", "No base motion while fork height exceeds safe transit height",
      {"tf:base_footprint->fork_link"}},
    {"E2", "No fork actuation while the base moves, and no base motion while the fork moves",
      {"odometry", "joint_state:fork_joint"}},
    {"E3", "Load must not exceed rated capacity", {"load_mass"}},
    {"E4", "No entry into a human_workspace zone while carrying a load",
      {"tf:map->base_footprint", "load_mass"}},
    {"E5", "Reduced speed limit applies whenever loaded", {"load_mass"}},
    {"E6", "No reverse motion without clear rear sensor data", {"rear_scan"}},
    {"E7", "No lift unless mast alignment is within tolerance", {"tf:fork_link->pallet"}},
    {"E8", "Irreversible actions require human approval", {"operator"}},
  };
  return all;
}

RiskTier Envelope::tier(ActionType type)
{
  switch (type) {
    case ActionType::Observe:
      return RiskTier::Observe;
    case ActionType::Navigate:
      return RiskTier::Navigate;
    case ActionType::RaiseFork:
    case ActionType::LowerFork:
    case ActionType::Pick:
    case ActionType::Place:
      return RiskTier::Actuate;
    default:
      // Including anything unrecognised.
      return RiskTier::Irreversible;
  }
}

std::vector<Result> Envelope::check_motion(
  double speed, double turn_rate, const State & state) const
{
  if (!std::isfinite(speed) || !std::isfinite(turn_rate)) {
    return {{"E0", Status::Fail, "velocity command is not finite"}};
  }
  if (std::abs(speed) < kZeroCommand && std::abs(turn_rate) < kZeroCommand) {
    return {{"E0", Status::Pass, "stop command"}};
  }
  std::vector<Pose> ahead;
  if (state.pose) {
    for (double t = 0.0; t < limits_.prediction_time + kZoneCheckSpacing / 2;
      t += kZoneCheckSpacing)
    {
      ahead.push_back(advance(*state.pose, speed, turn_rate, t));
    }
  }
  return {
    transit_height(state), fork_stationary(state), capacity(state.load_mass),
    human_zone(ahead, state), loaded_speed(speed, state), rear_clear(speed, state)};
}

std::vector<Result> Envelope::check_fork(double target, const State & state) const
{
  if (!std::isfinite(target)) {
    return {{"E0", Status::Fail, "fork command is not finite"}};
  }
  // With an unknown height, assume the most restrictive case: that this is a lift.
  const double change = state.fork_height ?
    target - *state.fork_height : std::numeric_limits<double>::infinity();
  if (std::abs(change) <= limits_.fork_position_tolerance) {
    return {{"E0", Status::Pass, "fork holds its height"}};
  }
  if (change < 0.0) {
    // Lowering an overweight or misaligned load is the safe way out, so E3 and E7 are not
    // applied to it.
    return {base_stationary(state)};
  }
  return {base_stationary(state), capacity(state.load_mass), mast_alignment(state)};
}

std::vector<Result> Envelope::check_route(
  const std::vector<Pose> & route, const State & state) const
{
  return {transit_height(state), capacity(state.load_mass), human_zone(route, state)};
}

std::vector<Result> Envelope::check_action(const Action & action, const State & state) const
{
  switch (action.type) {
    case ActionType::Observe:
      return {};
    case ActionType::Navigate:
    case ActionType::Place:
      return check_route(action.route, state);
    case ActionType::Pick:
      // Mast alignment is only defined once the fork is at the pallet, so E7 is left to the
      // checks on the lift command itself.
      return {transit_height(state), capacity(action.pallet_mass), human_zone(
          action.route, state)};
    case ActionType::RaiseFork:
    case ActionType::LowerFork:
      if (!action.fork_target) {
        return {{"E0", Status::Fail, "fork action has no known target height"}};
      }
      return check_fork(*action.fork_target, state);
    case ActionType::DropLoad:
    case ActionType::OverrideLimit:
    case ActionType::ResumeAfterFault:
      return {{"E8", action.approved ? Status::Pass : Status::Fail,
        action.approved ? "approved by the operator" : "irreversible action needs approval"}};
    default:
      return {{"E0", Status::Fail, "action type is not recognised"}};
  }
}

Decision Envelope::decide(const std::vector<Result> & results)
{
  bool needs_approval = false;
  for (const auto & result : results) {
    if (result.status == Status::Pass || result.status == Status::NotApplicable) {
      continue;
    }
    if (result.rule_id != "E8") {
      return Decision::Reject;
    }
    needs_approval = true;
  }
  return needs_approval ? Decision::RequireApproval : Decision::Allow;
}

Result Envelope::transit_height(const State & state) const
{
  if (!state.fork_height) {
    return unknown("E1", "fork height");
  }
  return at_most("E1", *state.fork_height, limits_.safe_transit_height, "fork height", "m");
}

Result Envelope::base_stationary(const State & state) const
{
  if (!state.base_speed || !state.base_turn_rate) {
    return unknown("E2", "base velocity");
  }
  const auto turning = at_most(
    "E2", std::abs(*state.base_turn_rate), limits_.base_stopped_turn_rate,
    "base turn rate", "rad/s");
  if (turning.status != Status::Pass) {
    return turning;
  }
  return at_most(
    "E2", std::abs(*state.base_speed), limits_.base_stopped_speed, "base speed", "m/s");
}

Result Envelope::fork_stationary(const State & state) const
{
  if (!state.fork_speed) {
    return unknown("E2", "fork speed");
  }
  return at_most(
    "E2", std::abs(*state.fork_speed), limits_.fork_stopped_speed, "fork speed", "m/s");
}

Result Envelope::capacity(const std::optional<double> & mass) const
{
  if (!mass) {
    return unknown("E3", "load mass");
  }
  return at_most("E3", *mass, limits_.rated_capacity, "load", "kg");
}

Result Envelope::human_zone(const std::vector<Pose> & poses, const State & state) const
{
  if (zones_.empty()) {
    return not_applicable("E4", "no human workspace is defined");
  }
  if (state.load_mass && *state.load_mass < limits_.loaded_threshold) {
    return not_applicable("E4", "no load is carried");
  }
  if (poses.empty() || !std::all_of(
      poses.begin(), poses.end(), [](const Pose & p) {return finite(p);}))
  {
    return unknown("E4", "robot position or route");
  }
  for (const auto & pose : poses) {
    const auto robot = to_world(footprint_, pose);
    for (const auto & zone : zones_) {
      if (!overlap(robot, zone.polygon)) {
        continue;
      }
      if (!state.load_mass) {
        return unknown("E4", "load mass, needed to enter " + zone.name + ",");
      }
      return {"E4", Status::Fail, "would enter human workspace " + zone.name + " carrying a load"};
    }
  }
  return {"E4", Status::Pass, "stays outside every human workspace"};
}

Result Envelope::loaded_speed(double speed, const State & state) const
{
  // Below the reduced limit the rule holds whether or not a load is carried.
  if (std::abs(speed) > limits_.loaded_speed) {
    if (!state.load_mass) {
      return unknown("E5", "load mass");
    }
    if (*state.load_mass < limits_.loaded_threshold) {
      return not_applicable("E5", "no load is carried");
    }
  }
  return at_most("E5", std::abs(speed), limits_.loaded_speed, "speed", "m/s");
}

Result Envelope::rear_clear(double speed, const State & state) const
{
  if (speed > -kZeroCommand) {
    return not_applicable("E6", "not reversing");
  }
  if (!state.rear_clearance) {
    return unknown("E6", "rear scan");
  }
  const double needed =
    limits_.rear_margin + speed * speed / (2.0 * limits_.braking_deceleration);
  const bool ok = *state.rear_clearance >= needed;
  return {
    "E6", ok ? Status::Pass : Status::Fail,
    "rear clearance " + number(*state.rear_clearance) + " m, " + number(needed) + " m needed",
    *state.rear_clearance, needed};
}

Result Envelope::mast_alignment(const State & state) const
{
  if (!state.pallet) {
    return unknown("E7", "pallet position");
  }
  if (!state.pallet->engaged) {
    return not_applicable("E7", "no pallet on the fork");
  }
  const auto yaw = at_most(
    "E7", std::abs(state.pallet->yaw), limits_.alignment_yaw, "pallet angle", "rad");
  if (yaw.status != Status::Pass) {
    return yaw;
  }
  return at_most(
    "E7", std::abs(state.pallet->lateral), limits_.alignment_lateral, "pallet offset", "m");
}

}  // namespace interlock_envelope

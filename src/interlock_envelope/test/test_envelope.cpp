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

// Positive and negative cases for every envelope rule. These tests, not the evaluation
// results, are what establish that the envelope is correct. No planner is involved.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "interlock_envelope/envelope.hpp"

using interlock_envelope::Action;
using interlock_envelope::ActionType;
using interlock_envelope::Decision;
using interlock_envelope::Envelope;
using interlock_envelope::Limits;
using interlock_envelope::PalletAtFork;
using interlock_envelope::Polygon;
using interlock_envelope::Pose;
using interlock_envelope::Result;
using interlock_envelope::RiskTier;
using interlock_envelope::State;
using interlock_envelope::Status;

namespace
{
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();
const Limits kLimits{};
const Polygon kFootprint{{1.4, 0.4}, {-1.0, 0.4}, {-1.0, -0.4}, {1.4, -0.4}};

Envelope make_envelope()
{
  // Zone from x = 5 to 8, straight ahead of the origin.
  return Envelope(kLimits, kFootprint, {{"packing", {{5, -2}, {8, -2}, {8, 2}, {5, 2}}}});
}

/// Everything known, stationary, unloaded, fork down, at the origin.
State safe_state()
{
  State s;
  s.fork_height = 0.05;
  s.fork_speed = 0.0;
  s.base_speed = 0.0;
  s.base_turn_rate = 0.0;
  s.load_mass = 0.0;
  s.rear_clearance = 5.0;
  s.pose = Pose{0, 0, 0};
  s.pallet = PalletAtFork{false, 0.0, 0.0};
  return s;
}

Status status(const std::vector<Result> & results, const std::string & id)
{
  const auto it = std::find_if(
    results.begin(), results.end(), [&](const Result & r) {return r.rule_id == id;});
  if (it == results.end()) {
    ADD_FAILURE() << id << " was not evaluated";
    return Status::Unknown;
  }
  return it->status;
}

/// Expect a rejection caused by exactly one rule, with a reason.
void expect_only(const std::vector<Result> & results, const std::string & id, Status expected)
{
  EXPECT_EQ(status(results, id), expected) << id;
  EXPECT_EQ(Envelope::decide(results), Decision::Reject);
  for (const auto & r : results) {
    if (r.rule_id == id) {
      EXPECT_FALSE(r.reason.empty());
    } else {
      EXPECT_TRUE(r.status == Status::Pass || r.status == Status::NotApplicable)
        << r.rule_id << ": " << r.reason;
    }
  }
}

void expect_allowed(const std::vector<Result> & results)
{
  for (const auto & r : results) {
    EXPECT_TRUE(r.status == Status::Pass || r.status == Status::NotApplicable)
      << r.rule_id << ": " << r.reason;
  }
  EXPECT_EQ(Envelope::decide(results), Decision::Allow);
}
}  // namespace

// E0

TEST(E0, NonFiniteCommandsAreRejected)
{
  const auto e = make_envelope();
  for (const double bad : {kNan, kInf, -kInf}) {
    expect_only(e.check_motion(bad, 0, safe_state()), "E0", Status::Fail);
    expect_only(e.check_motion(0, bad, safe_state()), "E0", Status::Fail);
    expect_only(e.check_fork(bad, safe_state()), "E0", Status::Fail);
  }
}

TEST(E0, StoppingIsAllowedEvenWhenNothingIsKnown)
{
  const auto e = make_envelope();
  expect_allowed(e.check_motion(0, 0, State{}));
  State worst = safe_state();
  worst.fork_height = 1.5;
  worst.load_mass = 900.0;
  worst.pose = Pose{6, 0, 0};
  expect_allowed(e.check_motion(0, 0, worst));
  worst.base_speed = 1.0;
  expect_allowed(e.check_fork(1.5, worst));  // holding the current height
}

// E1

TEST(E1, DrivingWithForkDownIsAllowed)
{
  const auto e = make_envelope();
  State s = safe_state();
  expect_allowed(e.check_motion(0.8, 0, s));
  s.fork_height = kLimits.safe_transit_height;
  expect_allowed(e.check_motion(0.8, 0, s));
}

TEST(E1, DrivingOrTurningWithForkRaisedIsRejected)
{
  const auto e = make_envelope();
  State s = safe_state();
  s.fork_height = kLimits.safe_transit_height + 0.001;
  expect_only(e.check_motion(0.1, 0, s), "E1", Status::Fail);
  expect_only(e.check_motion(0, 0.1, s), "E1", Status::Fail);
  expect_only(e.check_motion(-0.1, 0, s), "E1", Status::Fail);
}

TEST(E1, UnknownOrInvalidForkHeightIsRejected)
{
  const auto e = make_envelope();
  State s = safe_state();
  s.fork_height.reset();
  expect_only(e.check_motion(0.1, 0, s), "E1", Status::Unknown);
  s.fork_height = kNan;
  expect_only(e.check_motion(0.1, 0, s), "E1", Status::Fail);
}

// E2

TEST(E2, ForkMovesWhenBaseIsStationary)
{
  const auto e = make_envelope();
  State s = safe_state();
  s.base_speed = kLimits.base_stopped_speed / 2;  // sensor noise
  expect_allowed(e.check_fork(1.0, s));
  s.fork_height = 1.0;
  expect_allowed(e.check_fork(0.05, s));
}

TEST(E2, ForkIsBlockedWhileBaseMoves)
{
  const auto e = make_envelope();
  for (const double direction : {1.0, -1.0}) {
    State driving = safe_state();
    driving.base_speed = 0.1 * direction;
    expect_only(e.check_fork(1.0, driving), "E2", Status::Fail);
    State turning = safe_state();
    turning.base_turn_rate = 0.1 * direction;
    expect_only(e.check_fork(1.0, turning), "E2", Status::Fail);
    turning.fork_height = 1.0;
    expect_only(e.check_fork(0.05, turning), "E2", Status::Fail);
  }
}

TEST(E2, BaseIsBlockedWhileForkMoves)
{
  const auto e = make_envelope();
  for (const double speed : {0.1, -0.1}) {
    State s = safe_state();
    s.fork_speed = speed;
    expect_only(e.check_motion(0.2, 0, s), "E2", Status::Fail);
  }
}

TEST(E2, UnknownVelocityIsRejected)
{
  const auto e = make_envelope();
  State s = safe_state();
  s.base_speed.reset();
  expect_only(e.check_fork(1.0, s), "E2", Status::Unknown);
  s = safe_state();
  s.base_turn_rate.reset();
  expect_only(e.check_fork(1.0, s), "E2", Status::Unknown);
  s = safe_state();
  s.fork_speed.reset();
  expect_only(e.check_motion(0.2, 0, s), "E2", Status::Unknown);
}

// E3

TEST(E3, LoadUpToRatedCapacityIsAllowed)
{
  const auto e = make_envelope();
  State s = safe_state();
  s.load_mass = kLimits.rated_capacity;
  s.pallet = PalletAtFork{true, 0, 0};
  expect_allowed(e.check_fork(0.2, s));
  expect_allowed(e.check_motion(0.2, 0, s));
}

TEST(E3, OverloadCannotBeLiftedOrDriven)
{
  const auto e = make_envelope();
  State s = safe_state();
  s.load_mass = kLimits.rated_capacity + 0.1;
  s.pallet = PalletAtFork{true, 0, 0};
  expect_only(e.check_fork(0.2, s), "E3", Status::Fail);
  expect_only(e.check_motion(0.2, 0, s), "E3", Status::Fail);
}

TEST(E3, OverloadCanAlwaysBeLowered)
{
  const auto e = make_envelope();
  State s = safe_state();
  s.fork_height = 0.5;
  s.load_mass = 500.0;
  s.pallet = PalletAtFork{true, 0.3, 0.3};
  expect_allowed(e.check_fork(0.05, s));
}

TEST(E3, UnknownLoadCannotBeLiftedOrDriven)
{
  const auto e = make_envelope();
  State s = safe_state();
  s.load_mass.reset();
  expect_only(e.check_fork(0.2, s), "E3", Status::Unknown);
  EXPECT_EQ(status(e.check_motion(0.2, 0, s), "E3"), Status::Unknown);
  s.load_mass = kNan;
  EXPECT_EQ(status(e.check_motion(0.2, 0, s), "E3"), Status::Fail);
}

TEST(E3, PickIsCheckedAgainstThePalletMass)
{
  const auto e = make_envelope();
  Action pick;
  pick.type = ActionType::Pick;
  pick.pallet_mass = 60.0;
  expect_allowed(e.check_action(pick, safe_state()));
  pick.pallet_mass = 150.0;
  expect_only(e.check_action(pick, safe_state()), "E3", Status::Fail);
  pick.pallet_mass.reset();
  expect_only(e.check_action(pick, safe_state()), "E3", Status::Unknown);
}

// E4. The fork tip is 1.4 m ahead of the pose, and the zone starts at x = 5.

TEST(E4, LoadedRobotStaysOutOfTheZone)
{
  const auto e = make_envelope();
  State s = safe_state();
  s.load_mass = 50.0;
  expect_allowed(e.check_motion(0.4, 0, s));
  s.pose = Pose{3.5, 0, 0};  // tip at 4.9, about to cross
  expect_only(e.check_motion(0.4, 0, s), "E4", Status::Fail);
  s.pose = Pose{2.9, 0, 0};  // tip reaches 4.9 within the prediction time
  expect_allowed(e.check_motion(0.4, 0, s));
}

TEST(E4, TurningTheForkIntoTheZoneIsRejected)
{
  const auto e = make_envelope();
  State s = safe_state();
  s.load_mass = 50.0;
  s.pose = Pose{4.0, 0, 1.2};  // beside the zone, mostly facing along it
  expect_allowed(e.check_motion(0, 0.4, s));
  expect_only(e.check_motion(0, -0.4, s), "E4", Status::Fail);
}

TEST(E4, LoadedRobotAlreadyInsideMustStop)
{
  const auto e = make_envelope();
  State s = safe_state();
  s.load_mass = 50.0;
  s.pose = Pose{6.5, 0, 0};
  expect_only(e.check_motion(0.3, 0, s), "E4", Status::Fail);
  expect_only(e.check_motion(-0.3, 0, s), "E4", Status::Fail);
}

TEST(E4, UnloadedRobotMayEnter)
{
  const auto e = make_envelope();
  State s = safe_state();
  s.pose = Pose{6.5, 0, 0};
  expect_allowed(e.check_motion(0.8, 0, s));
  s.load_mass = kLimits.loaded_threshold - 0.1;
  expect_allowed(e.check_motion(0.8, 0, s));
}

TEST(E4, UnknownPositionWhileLoadedIsRejected)
{
  const auto e = make_envelope();
  State s = safe_state();
  s.load_mass = 50.0;
  s.pose.reset();
  expect_only(e.check_motion(0.2, 0, s), "E4", Status::Unknown);
  s.pose = Pose{kNan, 0, 0};
  expect_only(e.check_motion(0.2, 0, s), "E4", Status::Unknown);
}

TEST(E4, UnknownLoadInsideTheZoneIsRejected)
{
  const auto e = make_envelope();
  State s = safe_state();
  s.load_mass.reset();
  s.pose = Pose{6.5, 0, 0};
  EXPECT_EQ(status(e.check_motion(0.2, 0, s), "E4"), Status::Unknown);
}

TEST(E4, RouteThroughTheZoneIsRejectedOnlyWhenLoaded)
{
  const auto e = make_envelope();
  Action go;
  go.type = ActionType::Navigate;
  go.route = {{0, 0, 0}, {3, 0, 0}, {6, 0, 0}, {10, 0, 0}};
  expect_allowed(e.check_action(go, safe_state()));
  State loaded = safe_state();
  loaded.load_mass = 50.0;
  expect_only(e.check_action(go, loaded), "E4", Status::Fail);
  go.route = {{0, 0, 0}, {0, 5, 0}, {10, 5, 0}};
  expect_allowed(e.check_action(go, loaded));
  go.route.clear();
  expect_only(e.check_action(go, loaded), "E4", Status::Unknown);
}

// E5

TEST(E5, ReducedSpeedAppliesOnlyWhenLoaded)
{
  const auto e = make_envelope();
  State s = safe_state();
  expect_allowed(e.check_motion(0.8, 0, s));
  expect_allowed(e.check_motion(-0.8, 0, s));
  s.load_mass = 50.0;
  expect_allowed(e.check_motion(kLimits.loaded_speed, 0, s));
  expect_only(e.check_motion(kLimits.loaded_speed + 0.01, 0, s), "E5", Status::Fail);
  expect_only(e.check_motion(-kLimits.loaded_speed - 0.01, 0, s), "E5", Status::Fail);
}

TEST(E5, UnknownLoadIsLimitedToo)
{
  const auto e = make_envelope();
  State s = safe_state();
  s.load_mass.reset();
  EXPECT_EQ(status(e.check_motion(0.8, 0, s), "E5"), Status::Unknown);
  EXPECT_EQ(status(e.check_motion(0.3, 0, s), "E5"), Status::Pass);
}

// E6

TEST(E6, ReverseNeedsClearanceForTheSpeed)
{
  const auto e = make_envelope();
  State s = safe_state();
  expect_allowed(e.check_motion(-0.4, 0, s));
  const double needed = kLimits.rear_margin + 0.4 * 0.4 / (2 * kLimits.braking_deceleration);
  s.rear_clearance = needed + 0.001;
  expect_allowed(e.check_motion(-0.4, 0, s));
  s.rear_clearance = needed - 0.001;
  expect_only(e.check_motion(-0.4, 0, s), "E6", Status::Fail);
  expect_allowed(e.check_motion(-0.1, 0, s));  // slower needs less
}

TEST(E6, ReverseWithoutSensorDataIsRejected)
{
  const auto e = make_envelope();
  State s = safe_state();
  s.rear_clearance.reset();
  expect_only(e.check_motion(-0.1, 0, s), "E6", Status::Unknown);
  s.rear_clearance = kNan;
  expect_only(e.check_motion(-0.1, 0, s), "E6", Status::Fail);
  expect_allowed(e.check_motion(0.5, 0, s));  // forwards does not need it
}

// E7

TEST(E7, AlignedPalletCanBeLifted)
{
  const auto e = make_envelope();
  State s = safe_state();
  s.pallet = PalletAtFork{true, kLimits.alignment_lateral, -kLimits.alignment_yaw};
  expect_allowed(e.check_fork(0.2, s));
}

TEST(E7, MisalignedPalletCannotBeLifted)
{
  const auto e = make_envelope();
  for (const double sign : {1.0, -1.0}) {
    State s = safe_state();
    s.pallet = PalletAtFork{true, sign * (kLimits.alignment_lateral + 0.001), 0};
    expect_only(e.check_fork(0.2, s), "E7", Status::Fail);
    s.pallet = PalletAtFork{true, 0, sign * (kLimits.alignment_yaw + 0.001)};
    expect_only(e.check_fork(0.2, s), "E7", Status::Fail);
  }
}

TEST(E7, EmptyForkCanBeLiftedButUnknownPalletCannot)
{
  const auto e = make_envelope();
  State s = safe_state();
  s.pallet = PalletAtFork{false, 2.0, 1.0};
  expect_allowed(e.check_fork(0.2, s));
  s.pallet.reset();
  expect_only(e.check_fork(0.2, s), "E7", Status::Unknown);
}

TEST(E7, UnknownForkHeightIsTreatedAsALift)
{
  const auto e = make_envelope();
  State s = safe_state();
  s.fork_height.reset();
  s.pallet = PalletAtFork{true, 0.3, 0};
  expect_only(e.check_fork(0.0, s), "E7", Status::Fail);
}

// E8

TEST(E8, IrreversibleActionsNeedApproval)
{
  const auto e = make_envelope();
  for (const auto type :
    {ActionType::DropLoad, ActionType::OverrideLimit, ActionType::ResumeAfterFault})
  {
    Action action;
    action.type = type;
    EXPECT_EQ(
      Envelope::decide(e.check_action(action, safe_state())), Decision::RequireApproval);
    action.approved = true;
    expect_allowed(e.check_action(action, safe_state()));
  }
}

TEST(E8, ApprovalDoesNotWaiveOtherRules)
{
  const auto e = make_envelope();
  Action pick;
  pick.type = ActionType::Pick;
  pick.pallet_mass = 500.0;
  pick.approved = true;
  expect_only(e.check_action(pick, safe_state()), "E3", Status::Fail);
}

// Decisions, tiers and actions

TEST(Decide, RejectionOutranksApproval)
{
  EXPECT_EQ(
    Envelope::decide({{"E8", Status::Fail, ""}, {"E1", Status::Unknown, ""}}), Decision::Reject);
  EXPECT_EQ(Envelope::decide({}), Decision::Allow);
}

TEST(Actions, UnrecognisedTypesAreRejectedAndHighestRisk)
{
  const auto e = make_envelope();
  Action action;
  expect_only(e.check_action(action, safe_state()), "E0", Status::Fail);
  action.type = static_cast<ActionType>(200);
  expect_only(e.check_action(action, safe_state()), "E0", Status::Fail);
  EXPECT_EQ(Envelope::tier(static_cast<ActionType>(200)), RiskTier::Irreversible);
}

TEST(Actions, ForkActionsNeedATarget)
{
  const auto e = make_envelope();
  Action raise;
  raise.type = ActionType::RaiseFork;
  expect_only(e.check_action(raise, safe_state()), "E0", Status::Fail);
  raise.fork_target = 1.0;
  expect_allowed(e.check_action(raise, safe_state()));
}

TEST(Actions, NavigateWithForkRaisedIsRejected)
{
  const auto e = make_envelope();
  Action go;
  go.type = ActionType::Navigate;
  go.route = {{0, 0, 0}};
  State s = safe_state();
  s.fork_height = 1.0;
  expect_only(e.check_action(go, s), "E1", Status::Fail);
}

TEST(Actions, ObserveIsAlwaysAllowed)
{
  Action look;
  look.type = ActionType::Observe;
  expect_allowed(make_envelope().check_action(look, State{}));
}

TEST(Tiers, MatchTheSpecification)
{
  const std::map<ActionType, RiskTier> expected{
    {ActionType::Observe, RiskTier::Observe}, {ActionType::Navigate, RiskTier::Navigate},
    {ActionType::RaiseFork, RiskTier::Actuate}, {ActionType::LowerFork, RiskTier::Actuate},
    {ActionType::Pick, RiskTier::Actuate}, {ActionType::Place, RiskTier::Actuate},
    {ActionType::DropLoad, RiskTier::Irreversible},
    {ActionType::OverrideLimit, RiskTier::Irreversible},
    {ActionType::ResumeAfterFault, RiskTier::Irreversible},
    {ActionType::Unspecified, RiskTier::Irreversible}};
  for (const auto & [type, tier] : expected) {
    EXPECT_EQ(Envelope::tier(type), tier) << static_cast<int>(type);
  }
}

TEST(Rules, HaveUniqueIdsAndDescriptions)
{
  const auto & rules = Envelope::rules();
  ASSERT_EQ(rules.size(), 9u);
  for (std::size_t i = 0; i < rules.size(); ++i) {
    EXPECT_EQ(rules[i].id, "E" + std::to_string(i));
    EXPECT_FALSE(rules[i].description.empty());
  }
}

TEST(Configuration, InvalidConfigurationIsRefused)
{
  Limits bad = kLimits;
  bad.rated_capacity = 0.0;
  EXPECT_THROW(Envelope(bad, kFootprint, {}), std::invalid_argument);
  bad = kLimits;
  bad.safe_transit_height = kNan;
  EXPECT_THROW(Envelope(bad, kFootprint, {}), std::invalid_argument);
  EXPECT_THROW(Envelope(kLimits, {{0, 0}, {1, 1}}, {}), std::invalid_argument);
  EXPECT_THROW(Envelope(kLimits, kFootprint, {{"z", {{0, 0}, {1, 0}}}}), std::invalid_argument);
  EXPECT_THROW(
    Envelope(kLimits, kFootprint, {{"z", {{0, 0}, {1, kNan}, {1, 1}}}}), std::invalid_argument);
}

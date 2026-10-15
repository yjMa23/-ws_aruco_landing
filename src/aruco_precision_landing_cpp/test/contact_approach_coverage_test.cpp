// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <cfenv>
#include <cmath>
#include "aruco_precision_landing_cpp/contact_approach_coverage.hpp"
namespace aruco_precision_landing_cpp
{
namespace
{
using Status = ContactApproachStatus;
struct Fixture
{
  ContactPredictionPacket packet;
  ContactApproachPlan plan;
  ContactPredictionGuard guard{7, ContactPredictionClock::kSynthetic, ContactPredictionPurpose::kOfflineKnownSynthetic};
  explicit Fixture(int n = 2)
  {
    packet.clock = ContactPredictionClock::kSynthetic; packet.position_frame = ContactPredictionFrame::kLocalNed;
    packet.epoch = 7; packet.sequence = 1; packet.prediction_valid = true;
    packet.observation_time_s = packet.origin_time_s = packet.publish_time_s = packet.receive_time_s = 64;
    packet.maximum_observation_age_s = packet.maximum_transport_age_s = 0.25;
    packet.artifact_id = "KNOWN_SYNTHETIC_DEVELOPMENT"; packet.artifact_sha256 = std::string(64, 'b');
    packet.deck_motion = {5, 2, 3, 1}; for (auto & channel : packet.channels) {channel = {ContactPredictionScope::kKnownSyntheticDeterministic, 1};}
    for (int k = 0; k <= n; ++k) {ContactPredictionPoint point;
      point.mean.relative_time_s = k / 128.0; point.mean.orientation_deck_to_ned = {0, 1, 0, 0};
      point.required_channels = 15; packet.points.push_back(point);}
    EXPECT_EQ(guard.ingest(packet, 64), ContactPredictionStatus::kAccepted);
    plan.now_s = plan.begin_s = 64; plan.end_s = 64 + n / 128.0;
    plan.entry_control.collective_thrust_n = 14.715;
    for (int k = 0; k < n; ++k) {ContactApproachCell cell; cell.hold_sequence = 1;
      cell.left = use(k); cell.right = use(k + 1); plan.cells.push_back(cell);}
    plan.terminal = use(n);
  }
  ContactPredictionUse use(int k)
  {
    ContactPredictionUse u; u.epoch = 7; u.clock = packet.clock; u.expected_generation = guard.generation();
    u.source_sequence = packet.sequence; u.point_index = k; u.now_s = 64;
    u.execution_anchor_time_s = u.interval_begin_s = u.interval_end_s = 64 + k / 128.0;
    u.execution.parameters = TerminalNominalModel::synthetic_development_parameters();
    u.execution.state.position_com_ned_m = {.02, -.01, -.202};
    u.execution.control = plan.entry_control; u.execution.previous_control = plan.entry_control;
    u.execution.uav_motion = {5, 20, 3, 4}; return u;
  }
  ContactApproachResult evaluate() {return ContactApproachCoverage::evaluate(guard, plan);}
};
void rejected(const ContactApproachResult & r, Status status)
{
  EXPECT_EQ(r.status, status) << r.reason; EXPECT_FALSE(r.valid); EXPECT_FALSE(r.path_feasible);
  EXPECT_FALSE(r.terminal_feasible); EXPECT_TRUE(r.cells.empty());
  EXPECT_TRUE(r.path_lower.array().isNaN().all()); EXPECT_TRUE(r.terminal_lower.array().isNaN().all());
  EXPECT_FALSE(r.runtime_qualified); EXPECT_FALSE(r.formal_roundoff_qualified);
}
TEST(ContactApproachCoverage, FullSecondBeforeContactCoveredWithStrictMargins)
{
  Fixture f(128); const auto r = f.evaluate(); ASSERT_TRUE(r.valid) << r.reason;
  EXPECT_TRUE(r.path_feasible); EXPECT_TRUE(r.terminal_feasible); EXPECT_EQ(r.cells.size(), 128U);
  EXPECT_FALSE(r.runtime_qualified); EXPECT_FALSE(r.formal_roundoff_qualified);
  EXPECT_GT(r.path_lower.minCoeff(), 0); EXPECT_GT(r.terminal_lower.minCoeff(), 0);
  const auto point = f.guard.prepare(f.plan.cells.front().left); ASSERT_TRUE(point.contact_input);
  EXPECT_LT(r.path_lower(0), point.margins.path_lower(0));
}
TEST(ContactApproachCoverage, EndpointPassDoesNotHideInteriorPenetration)
{
  Fixture f(1); auto & c = f.plan.cells[0]; c.left.execution_anchor_time_s = c.left.interval_begin_s = c.left.interval_end_s = 64;
  c.right.execution_anchor_time_s = c.right.interval_begin_s = c.right.interval_end_s = 64.05;
  f.packet.sequence = 2; f.packet.points[1].mean.relative_time_s = 0.05;
  ASSERT_EQ(f.guard.ingest(f.packet, 64), ContactPredictionStatus::kAccepted);
  c.left.source_sequence = c.right.source_sequence = 2;
  c.left.execution.control.collective_thrust_n = 20.715; c.right.execution.control = c.left.execution.control;
  f.plan.entry_control = c.left.execution.control; c.left.execution.previous_control = c.right.execution.previous_control = f.plan.entry_control;
  c.left.execution.state.position_com_ned_m.z() = -.198; c.left.execution.state.velocity_com_ned_mps.z() = .1;
  ASSERT_TRUE(TerminalNominalModel::rk4_step(c.left.execution.state, c.left.execution.control,
    c.left.execution.parameters, .05, &c.right.execution.state));
  f.plan.end_s = 64.05; f.plan.terminal = c.right;
  const auto left = f.guard.prepare(c.left); const auto right = f.guard.prepare(c.right);
  ASSERT_TRUE(left.contact_input && right.contact_input); EXPECT_GT(left.margins.path_lower.minCoeff(), 0);
  EXPECT_GT(right.margins.path_lower.minCoeff(), 0);
  TerminalNominalState middle; ASSERT_TRUE(TerminalNominalModel::rk4_step(c.left.execution.state, c.left.execution.control,
    c.left.execution.parameters, .025, &middle));
  auto query = c.left; query.execution.state = middle; const auto interior = f.guard.prepare(query);
  EXPECT_LT(interior.margins.path_lower(0), 0);
  const auto r = f.evaluate(); ASSERT_TRUE(r.valid) << r.reason; EXPECT_FALSE(r.path_feasible);
  EXPECT_LT(r.path_lower(0), 0);
}
TEST(ContactApproachCoverage, NextafterHoleOverlapAndReorderedCellReject)
{
  for (int k = 0; k < 3; ++k) {Fixture f;
    auto & u = f.plan.cells[1].left;
    if (k < 2) {u.execution_anchor_time_s = std::nextafter(u.execution_anchor_time_s, k == 0 ? 65 : 63);
      u.interval_begin_s = u.interval_end_s = u.execution_anchor_time_s;}
    else {std::swap(f.plan.cells[0], f.plan.cells[1]);}
    rejected(f.evaluate(), Status::kInvalidStructure);}
}
TEST(ContactApproachCoverage, WholeSuffixCapacityAndFiniteTimeRequired)
{
  for (int k = 0; k < 4; ++k) {Fixture f;
    if (k == 0) {f.plan.cells.clear();}
    if (k == 1) {f.plan.cells.resize(257);}
    if (k == 2) {f.plan.cells.back().right.execution_anchor_time_s = std::numeric_limits<double>::infinity();}
    if (k == 3) {f.plan.end_s += 1;}
    rejected(f.evaluate(), Status::kInvalidStructure);}
}
TEST(ContactApproachCoverage, CellCannotSpanControlOrHistoryChange)
{
  for (int k = 0; k < 4; ++k) {Fixture f; auto & u = f.plan.cells[0].right.execution;
    if (k == 0) {u.control.collective_thrust_n += .1;}
    if (k == 1) {u.previous_control.body_rate_sp_frd_radps.x() = .1;}
    if (k == 2) {u.thrust_error_n = .001;}
    if (k == 3) {u.uav_motion.speed_mps += 1;}
    rejected(f.evaluate(), Status::kHistoryMismatch);}
}
TEST(ContactApproachCoverage, EntryControlAndItsActualBallCannotBeForgotten)
{
  for (int k = 0; k < 3; ++k) {Fixture f;
    if (k == 0) {f.plan.entry_control.collective_thrust_n += .1;}
    if (k == 1) {f.plan.entry_thrust_error_n = .01;}
    if (k == 2) {f.plan.entry_rate_error_radps = .01;}
    rejected(f.evaluate(), Status::kHistoryMismatch);}
}
TEST(ContactApproachCoverage, ExplicitSwitchChecksBothLimitsAndPreviousActual)
{
  Fixture f; f.plan.cells[1].hold_sequence = 2;
  for (auto * u : {&f.plan.cells[1].left, &f.plan.cells[1].right}) {u->execution.previous_control = f.plan.cells[0].right.execution.control;}
  f.plan.terminal = f.plan.cells[1].right; const auto r = f.evaluate(); ASSERT_TRUE(r.valid) << r.reason;
  EXPECT_TRUE(r.path_feasible); f.plan.cells[1].left.execution.previous_control.collective_thrust_n += .1;
  f.plan.cells[1].right.execution.previous_control = f.plan.cells[1].left.execution.previous_control;
  rejected(f.evaluate(), Status::kHistoryMismatch);
}
TEST(ContactApproachCoverage, HoldSequenceCannotSkipOrRewind)
{
  for (int k = 0; k < 3; ++k) {Fixture f;
    f.plan.cells[0].hold_sequence = 2; f.plan.cells[1].hold_sequence = k == 0 ? 0 : (k == 1 ? 1 : 4);
    rejected(f.evaluate(), k == 0 ? Status::kInvalidStructure : Status::kHistoryMismatch);}
}
TEST(ContactApproachCoverage, StateDiscontinuityAndPointAliasAtSwitchReject)
{
  for (bool alias : {false, true}) {Fixture f;
    if (alias) {f.plan.cells[1].left.point_index = 0;} else {f.plan.cells[1].left.execution.state.position_com_ned_m.x() += 1e-6;}
    rejected(f.evaluate(), Status::kInvalidStructure);}
}
TEST(ContactApproachCoverage, QuaternionSignAtBoundaryRepresentsSameRotation)
{
  Fixture f; f.plan.cells[0].right.execution.state.orientation_body_frd_to_ned.coeffs() *= -1;
  const auto r = f.evaluate(); ASSERT_TRUE(r.valid) << r.reason; EXPECT_TRUE(r.path_feasible);
}
TEST(ContactApproachCoverage, FakeEndpointDoesNotPassMeanDynamicsClosure)
{
  Fixture f; f.plan.cells.back().right.execution.state.position_com_ned_m.x() += 1e-4;
  f.plan.terminal = f.plan.cells.back().right; rejected(f.evaluate(), Status::kDynamicsMismatch);
}
TEST(ContactApproachCoverage, PhysicalParametersOrSourceIdentityCannotMix)
{
  for (int k = 0; k < 4; ++k) {Fixture f; auto & u = f.plan.cells.back().right;
    if (k == 0) {u.execution.parameters.mass_kg += .1;}
    if (k == 1) {u.source_sequence += 1;}
    if (k == 2) {u.expected_generation += 1;}
    if (k == 3) {u.clock = ContactPredictionClock::kRos;}
    rejected(f.evaluate(), Status::kInvalidStructure);}
}
TEST(ContactApproachCoverage, HZeroAndTailInvalidateNoPartialPath)
{
  for (bool tail : {false, true}) {Fixture f;
    f.packet.sequence = 2; if (tail) {f.packet.tail_or_ood = true;} else {f.packet.channels[0].trusted_horizon_s = 0;}
    EXPECT_NE(f.guard.ingest(f.packet, 64), ContactPredictionStatus::kAccepted);
    rejected(f.evaluate(), Status::kPredictionRejected);}
}
TEST(ContactApproachCoverage, StaleClockAndResetCannotConsumeOldWitness)
{
  for (int k = 0; k < 3; ++k) {Fixture f(128);
    if (k == 2) {f.guard.reset(7, ContactPredictionClock::kSynthetic); ASSERT_EQ(f.guard.ingest(f.packet, 64), ContactPredictionStatus::kAccepted);}
    else {const double now = k == 0 ? 64.26 : 63.9; f.plan.now_s = now;
      for (auto & c : f.plan.cells) {c.left.now_s = c.right.now_s = now;} f.plan.terminal.now_s = now;
      if (k == 0) {f.plan.cells.erase(f.plan.cells.begin(), f.plan.cells.begin() + 64);
        f.plan.begin_s = f.plan.cells.front().left.execution_anchor_time_s;}}
    rejected(f.evaluate(), Status::kPredictionRejected);}
}
TEST(ContactApproachCoverage, TerminalCannotCrossHoldChangeOrInventAnchor)
{
  for (int k = 0; k < 3; ++k) {Fixture f;
    f.plan.cells[1].hold_sequence = 2; f.plan.terminal = f.plan.cells[1].right;
    if (k == 0) {f.plan.terminal.interval_begin_s = 64;}
    if (k == 1) {f.plan.terminal.execution_anchor_time_s -= .001;}
    if (k == 2) {f.plan.terminal.point_index = 0;}
    rejected(f.evaluate(), Status::kTerminalMismatch);}
}
TEST(ContactApproachCoverage, TerminalCannotShrinkExecutionSetOrMotionEnvelope)
{
  for (int k = 0; k < 4; ++k) {Fixture f;
    f.plan.cells.back().right.execution.uav = {.001, .001, .001, 0};
    f.plan.terminal = f.plan.cells.back().right;
    if (k < 3) {double * radii[]{&f.plan.terminal.execution.uav.position_m, &f.plan.terminal.execution.uav.velocity_mps,
        &f.plan.terminal.execution.uav.orientation_rad}; *radii[k] = 0;}
    else {f.plan.terminal.execution.uav_motion.speed_mps = 4;}
    rejected(f.evaluate(), Status::kTerminalMismatch);}
}
TEST(ContactApproachCoverage, ContactTimeSetIsActuallyPropagated)
{
  Fixture f(128); f.plan.cells.erase(f.plan.cells.begin(), f.plan.cells.begin() + 16);
  f.plan.cells.resize(64); f.plan.begin_s = f.plan.cells.front().left.execution_anchor_time_s;
  f.plan.end_s = f.plan.cells.back().right.execution_anchor_time_s; f.plan.terminal = f.plan.cells.back().right;
  const auto zero = f.evaluate(); ASSERT_TRUE(zero.valid) << zero.reason;
  f.plan.terminal.interval_begin_s -= 1e-5;
  const auto wide = f.evaluate(); ASSERT_TRUE(wide.valid) << wide.reason;
  EXPECT_LT(wide.terminal_lower.minCoeff(), zero.terminal_lower.minCoeff());
}
TEST(ContactApproachCoverage, GlobalNonzeroPhaseRemainsInsideCoverageAndOnlyTightens)
{
  Fixture f(128); f.plan.cells.erase(f.plan.cells.begin(), f.plan.cells.begin() + 16); f.plan.cells.resize(64);
  f.plan.begin_s = f.plan.cells.front().left.execution_anchor_time_s; f.plan.end_s = f.plan.cells.back().right.execution_anchor_time_s;
  f.plan.terminal = f.plan.cells.back().right; const auto zero = f.evaluate(); ASSERT_TRUE(zero.valid);
  for (auto & c : f.plan.cells) {c.left.relative_clock_error_s = c.right.relative_clock_error_s = .0001;
    c.left.contact_time_error_s = c.right.contact_time_error_s = .0001;}
  f.plan.terminal.relative_clock_error_s = f.plan.terminal.contact_time_error_s = .0001;
  const auto r = f.evaluate(); ASSERT_TRUE(r.valid) << r.reason;
  EXPECT_LE((r.path_lower - zero.path_lower).maxCoeff(), 0); EXPECT_LE((r.terminal_lower - zero.terminal_lower).maxCoeff(), 0);
  f.plan.cells.back().right.contact_time_error_s = .0002; rejected(f.evaluate(), Status::kInvalidStructure);
}
TEST(ContactApproachCoverage, PointPassCannotRescueWholeCellPhysicsEnvelope)
{
  for (int k = 0; k < 2; ++k) {Fixture f; for (auto & c : f.plan.cells) {for (auto * u : {&c.left, &c.right}) {
      if (k == 0) {u->execution.uav_motion.acceleration_mps2 = 0;} else {u->execution.uav_motion.speed_mps = 0;}}}
    f.plan.terminal = f.plan.cells.back().right; const auto point = f.guard.prepare(f.plan.cells[0].left);
    ASSERT_TRUE(point.contact_input); rejected(f.evaluate(), Status::kEnvelopeInvalid);}
}
TEST(ContactApproachCoverage, MarginFailuresRemainNegativeAndQualifiedFlagsFalse)
{
  Fixture f; for (auto & c : f.plan.cells) {c.left.execution.state.position_com_ned_m.z() =
      c.right.execution.state.position_com_ned_m.z() = -.195;} f.plan.terminal = f.plan.cells.back().right;
  const auto r = f.evaluate(); ASSERT_TRUE(r.valid) << r.reason; EXPECT_FALSE(r.path_feasible); EXPECT_LT(r.path_lower(0), 0);
  EXPECT_FALSE(r.runtime_qualified); EXPECT_FALSE(r.formal_roundoff_qualified);
}
TEST(ContactApproachCoverage, ErrorAndMotionIncreaseNeverMakesInfeasibleFeasible)
{
  for (int channel = 0; channel < 5; ++channel) {Fixture f; ContactApproachResult last;
    for (int level = 0; level < 12; ++level) {const double v = level * .0001;
      for (auto & c : f.plan.cells) {for (auto * u : {&c.left, &c.right}) {
        double * radii[]{&u->execution.uav.position_m, &u->execution.uav.velocity_mps,
          &u->execution.uav.orientation_rad, &u->execution.uav.angular_velocity_radps};
        if (channel < 4) {*radii[channel] = v;} else {u->execution.uav_motion.acceleration_mps2 = 20 + level;}
}}
      f.plan.terminal = f.plan.cells.back().right; const auto r = f.evaluate(); ASSERT_TRUE(r.valid) << r.reason;
      if (level) {EXPECT_LE((r.path_lower - last.path_lower).maxCoeff(), 0); EXPECT_LE((r.terminal_lower - last.terminal_lower).maxCoeff(), 0);
        EXPECT_FALSE(r.path_feasible && !last.path_feasible); EXPECT_FALSE(r.terminal_feasible && !last.terminal_feasible);}
      last = r;}}
}
TEST(ContactApproachCoverage, InvalidRoundingModeFailsClosedAndRestoresEnvironment)
{
  Fixture f; const int original = std::fegetround(); ASSERT_EQ(std::fesetround(FE_UPWARD), 0);
  const auto r = f.evaluate(); std::fesetround(original); rejected(r, Status::kNumericInvalid);
}
TEST(ContactApproachCoverage, ArithmeticOverflowHasNoPartialPayload)
{
  Fixture f; for (auto & c : f.plan.cells) {c.left.execution.uav_motion.speed_mps =
      c.right.execution.uav_motion.speed_mps = std::numeric_limits<double>::max();}
  f.plan.terminal = f.plan.cells.back().right; rejected(f.evaluate(), Status::kNumericInvalid);
}
}  // namespace
}  // namespace aruco_precision_landing_cpp

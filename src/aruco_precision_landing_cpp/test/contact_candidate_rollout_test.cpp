// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <cfenv>
#include <cmath>
#include "aruco_precision_landing_cpp/contact_candidate_rollout.hpp"
namespace aruco_precision_landing_cpp
{
namespace
{
struct Fixture
{
  ContactPredictionPacket packet;
  ContactCandidateRolloutRequest request;
  ContactPredictionGuard guard{7, ContactPredictionClock::kSynthetic, ContactPredictionPurpose::kOfflineKnownSynthetic};
  explicit Fixture(int holds = 2)
  {
    packet.clock = ContactPredictionClock::kSynthetic; packet.position_frame = ContactPredictionFrame::kLocalNed;
    packet.epoch = 7; packet.sequence = 1; packet.prediction_valid = true;
    packet.observation_time_s = packet.origin_time_s = packet.publish_time_s = packet.receive_time_s = 64;
    packet.maximum_observation_age_s = packet.maximum_transport_age_s = .25;
    packet.artifact_id = "KNOWN_SYNTHETIC_DEVELOPMENT_DENSE"; packet.artifact_sha256 = std::string(64, 'c');
    packet.deck_motion = {5, 2, 3, 1};
    for (auto & channel : packet.channels) {channel = {ContactPredictionScope::kKnownSyntheticDeterministic, 1};}
    for (int k = 0; k <= 10 * holds; ++k) {
      const double time = 64 + .005 * k; ContactPredictionPoint point;
      point.mean.relative_time_s = time - 64; point.mean.orientation_deck_to_ned = {0, 1, 0, 0};
      point.required_channels = 15; packet.points.push_back(point); request.points.push_back({time, static_cast<std::size_t>(k)});
    }
    request.initial.epoch = 7; request.initial.clock = packet.clock; request.initial.source_sequence = 1;
    request.initial.now_s = request.initial.execution_anchor_time_s = request.initial.interval_begin_s = request.initial.interval_end_s = 64;
    auto & x = request.initial.execution;
    x.parameters = TerminalNominalModel::synthetic_development_parameters(); x.state.position_com_ned_m = {.02, -.01, -.202};
    x.previous_control.collective_thrust_n = 14.715; x.control = x.previous_control; x.uav_motion = {5, 20, 3, 4};
    for (int k = 1; k <= holds; ++k) {request.holds.push_back({64 + .05 * k, x.previous_control, 0, 0});}
    request.terminal_interval_begin_s = request.holds.back().end_s;
    reload();
  }
  void reload()
  {
    EXPECT_EQ(guard.ingest(packet, 64), ContactPredictionStatus::kAccepted);
    request.initial.expected_generation = guard.generation(); request.initial.source_sequence = packet.sequence;
  }
  ContactCandidateRolloutResult build() {return ContactCandidateRollout::build(guard, request);}
};
void rejected(const ContactCandidateRolloutResult & r)
{
  EXPECT_FALSE(r.plan); EXPECT_FALSE(r.coverage.valid); EXPECT_FALSE(r.coverage.path_feasible);
  EXPECT_FALSE(r.coverage.terminal_feasible); EXPECT_TRUE(r.coverage.cells.empty());
  EXPECT_TRUE(r.coverage.path_lower.array().isNaN().all()); EXPECT_TRUE(r.coverage.terminal_lower.array().isNaN().all());
  EXPECT_FALSE(r.coverage.runtime_qualified); EXPECT_FALSE(r.coverage.formal_roundoff_qualified);
}
TEST(ContactCandidateRollout, FullSecondControlsRolledAndNumericalBallsGrow)
{
  Fixture f(20); const auto r = f.build(); ASSERT_TRUE(r.plan) << r.coverage.reason;
  EXPECT_TRUE(r.coverage.path_feasible); EXPECT_TRUE(r.coverage.terminal_feasible); EXPECT_EQ(r.plan->cells.size(), 200U);
  EXPECT_FALSE(r.coverage.runtime_qualified); EXPECT_FALSE(r.coverage.formal_roundoff_qualified);
  const auto & a = r.plan->cells.front().left.execution; const auto & b = r.plan->cells.back().right.execution;
  EXPECT_LT((a.state.position_com_ned_m - b.state.position_com_ned_m).norm(), 1e-12);
  EXPECT_GE(b.uav.position_m, 200 * ContactCandidateRollout::kNumericalAllowance);
  EXPECT_GE(b.uav.velocity_mps, 200 * ContactCandidateRollout::kNumericalAllowance);
  EXPECT_GE(b.uav.orientation_rad, 200 * ContactCandidateRollout::kNumericalAllowance);
}
TEST(ContactCandidateRollout, SwitchUsesBothControlsAndTheirTruePreviousBalls)
{
  Fixture f; f.request.initial.execution.previous_thrust_error_n = .003;
  f.request.initial.execution.previous_rate_error_radps = .002;
  f.request.holds[0].thrust_error_n = .001; f.request.holds[0].rate_error_radps = .0001;
  f.request.holds[1].control.collective_thrust_n += .1; f.request.holds[1].control.body_rate_sp_frd_radps.x() = .01;
  const auto r = f.build(); ASSERT_TRUE(r.plan) << r.coverage.reason;
  const auto & l = r.plan->cells[9].right; const auto & u = r.plan->cells[10].left;
  EXPECT_EQ(l.execution_anchor_time_s, u.execution_anchor_time_s); EXPECT_EQ(l.point_index, u.point_index);
  EXPECT_EQ(l.execution.state.position_com_ned_m, u.execution.state.position_com_ned_m);
  EXPECT_EQ(u.execution.previous_control.collective_thrust_n, l.execution.control.collective_thrust_n);
  EXPECT_EQ(u.execution.previous_thrust_error_n, .001); EXPECT_EQ(u.execution.previous_rate_error_radps, .0001);
  EXPECT_EQ(r.plan->cells.front().left.execution.previous_thrust_error_n, .003);
  EXPECT_EQ(r.plan->cells[9].hold_sequence, 1U); EXPECT_EQ(r.plan->cells[10].hold_sequence, 2U);
}
TEST(ContactCandidateRollout, HoldsAndCompleteGridAreBounded)
{
  for (int k = 0; k < 5; ++k) {Fixture f;
    if (k == 0) {f.request.holds.clear();} if (k == 1) {f.request.holds.resize(21);}
    if (k == 2) {f.request.points.clear();} if (k == 3) {f.request.points.resize(1);}
    if (k == 4) {f.request.points.resize(257);}
    rejected(f.build());}
}
TEST(ContactCandidateRollout, FutureInitialOrMismatchedFirstAndLastCannotOmitCoverage)
{
  for (int k = 0; k < 4; ++k) {Fixture f;
    if (k == 0) {f.request.initial.execution_anchor_time_s += .001;}
    if (k == 1) {f.request.initial.interval_begin_s -= .001;}
    if (k == 2) {f.request.points.front().time_s += .001;}
    if (k == 3) {f.request.points.back().time_s -= .001;}
    rejected(f.build());}
}
TEST(ContactCandidateRollout, MissingExactSwitchCannotCrossHeldControl)
{
  Fixture f; f.request.points.erase(f.request.points.begin() + 10); rejected(f.build());
}
TEST(ContactCandidateRollout, DuplicateReorderedOrUnrefinedTimesReject)
{
  for (int k = 0; k < 4; ++k) {Fixture f;
    if (k == 0) {f.request.points[2].time_s = f.request.points[1].time_s;}
    if (k == 1) {std::swap(f.request.points[1], f.request.points[2]);}
    if (k == 2) {f.request.points.erase(f.request.points.begin()+1, f.request.points.begin()+9);}
    if (k == 3) {f.request.points[1].time_s = std::numeric_limits<double>::infinity();}
    rejected(f.build());}
}
TEST(ContactCandidateRollout, PointIndicesMustBeOrderedAndPresentInSource)
{
  for (int k = 0; k < 3; ++k) {Fixture f;
    if (k == 0) {f.request.points[2].point_index = 1;}
    if (k == 1) {f.request.points.back().point_index = 0;}
    if (k == 2) {f.request.points.back().point_index = 255;}
    rejected(f.build());}
}
TEST(ContactCandidateRollout, InvalidInitialStatePhysicsOrErrorCannotPropagate)
{
  for (int k = 0; k < 5; ++k) {Fixture f; auto & i = f.request.initial.execution;
    if (k == 0) {i.uav.position_m = -.01;} if (k == 1) {i.uav.velocity_mps = NAN;}
    if (k == 2) {i.uav.orientation_rad = 4;} if (k == 3) {i.parameters.mass_kg = 0;}
    if (k == 4) {i.state.orientation_body_frd_to_ned = {0, 0, 0, 0};}
    rejected(f.build());}
}
TEST(ContactCandidateRollout, InvalidCurrentOrPreviousControlAndBallReject)
{
  for (int k = 0; k < 6; ++k) {Fixture f;
    if (k == 0) {f.request.holds[0].control.collective_thrust_n = NAN;}
    if (k == 1) {f.request.holds[0].thrust_error_n = -.01;}
    if (k == 2) {f.request.holds[1].rate_error_radps = NAN;}
    if (k == 3) {f.request.initial.execution.previous_control.body_rate_sp_frd_radps.x() = NAN;}
    if (k == 4) {f.request.initial.execution.previous_thrust_error_n = -.01;}
    if (k == 5) {f.request.holds[0].end_s = 64;}
    rejected(f.build());}
}
TEST(ContactCandidateRollout, TerminalSetCannotCrossSwitchOrExtendPastControls)
{
  for (int k = 0; k < 3; ++k) {Fixture f;
    f.request.terminal_interval_begin_s = k == 0 ? 64.01 : (k == 1 ? 64.2 : NAN); rejected(f.build());}
}
TEST(ContactCandidateRollout, NonzeroTerminalTimeSupportUsesExpandedStateAndDeck)
{
  Fixture f; const auto narrow = f.build(); ASSERT_TRUE(narrow.plan);
  f.request.terminal_interval_begin_s -= .001; const auto broad = f.build(); ASSERT_TRUE(broad.plan) << broad.coverage.reason;
  EXPECT_LT(broad.coverage.terminal_lower.minCoeff(), narrow.coverage.terminal_lower.minCoeff());
}
TEST(ContactCandidateRollout, PredictionIdentityResetAndStalenessNeverReturnPartialPlan)
{
  for (int k = 0; k < 6; ++k) {Fixture f;
    if (k == 0) {++f.request.initial.source_sequence;} if (k == 1) {++f.request.initial.expected_generation;}
    if (k == 2) {++f.request.initial.epoch;} if (k == 3) {f.request.initial.clock = ContactPredictionClock::kRos;}
    if (k == 4) {f.guard.reset(7, ContactPredictionClock::kSynthetic);}
    if (k == 5) {f.packet.sequence = 2; f.packet.maximum_observation_age_s = .05;
      ASSERT_EQ(f.guard.ingest(f.packet, 64.06), ContactPredictionStatus::kStale);}
    rejected(f.build());}
}
TEST(ContactCandidateRollout, HZeroShortHAndTimePhaseBoundaryFailClosed)
{
  for (int k = 0; k < 3; ++k) {Fixture f;
    if (k < 2) {f.packet.sequence = 2; f.packet.channels[0].trusted_horizon_s = k ? .05 : 0;
      if (k) {f.reload();} else {EXPECT_EQ(f.guard.ingest(f.packet, 64), ContactPredictionStatus::kNotCalibrated);}}
    else {f.request.initial.relative_clock_error_s = .001;}
    rejected(f.build());}
}
TEST(ContactCandidateRollout, PositiveCommonPhaseRequiresActualPredictionPrefixAndSuffix)
{
  Fixture f; f.packet.sequence = 2; f.packet.origin_time_s = f.packet.observation_time_s = 63.875;
  for (auto & p : f.packet.points) {p.mean.relative_time_s += .125;}
  auto first = f.packet.points.front(); first.mean.relative_time_s = 0; f.packet.points.insert(f.packet.points.begin(), first);
  auto last = f.packet.points.back(); last.mean.relative_time_s += .125; f.packet.points.push_back(last);
  for (auto & p : f.request.points) {++p.point_index;} ++f.request.initial.point_index;
  f.request.initial.relative_clock_error_s = .0001; f.request.initial.contact_time_error_s = .0001;
  f.reload(); const auto r = f.build(); ASSERT_TRUE(r.plan) << r.coverage.reason;
  EXPECT_GT(r.coverage.cells[0].enclosing_duration_s, .005);
}
TEST(ContactCandidateRollout, LegalNegativeMarginsArePreserved)
{
  Fixture f; f.request.initial.execution.state.position_com_ned_m.z() = -.18;
  const auto r = f.build(); ASSERT_TRUE(r.plan) << r.coverage.reason;
  EXPECT_FALSE(r.coverage.path_feasible); EXPECT_LT(r.coverage.path_lower.minCoeff(), 0);
}
TEST(ContactCandidateRollout, InitialAndHeldUncertaintyCannotRelaxMargins)
{
  for (int channel = 0; channel < 5; ++channel) {Eigen::Matrix<double, 81, 1> previous;
    for (int level = 0; level < 6; ++level) {Fixture f; const double e = level * .0001;
      auto & u = f.request.initial.execution.uav;
      if (channel == 0) {u.position_m = e;} if (channel == 1) {u.velocity_mps = e;}
      if (channel == 2) {u.orientation_rad = e;}
      for (auto & h : f.request.holds) {if (channel == 3) {h.thrust_error_n = e;} if (channel == 4) {h.rate_error_radps = e;}}
      const auto r = f.build(); ASSERT_TRUE(r.plan) << r.coverage.reason;
      Eigen::Matrix<double, 81, 1> current; current << r.coverage.path_lower, r.coverage.terminal_lower;
      if (level) {EXPECT_TRUE((current.array() <= previous.array() + 1e-14).all());}
      previous = current;
    }
  }
}
TEST(ContactCandidateRollout, BallOverflowReturnsNoPartial)
{
  Fixture f; f.request.initial.execution.uav.velocity_mps = std::numeric_limits<double>::max();
  f.request.initial.execution.uav.position_m = std::numeric_limits<double>::max(); rejected(f.build());
}
TEST(ContactCandidateRollout, InvalidRoundModeRejectsAndIsRestored)
{
  Fixture f; const int old = std::fegetround(); ASSERT_EQ(std::fesetround(FE_UPWARD), 0);
  const auto r = f.build(); ASSERT_EQ(std::fesetround(old), 0); rejected(r);
  EXPECT_EQ(r.coverage.status, ContactApproachStatus::kNumericInvalid);
}
}  // namespace
}  // namespace aruco_precision_landing_cpp

namespace aruco_precision_landing_cpp
{
namespace
{
TEST(ContactCandidateRollout, ActualExecutionStartIsNotRequiredToRewriteImmutableSourceAnchor)
{
  Fixture f(1); const double origin = 1005.05, actual = 1005.1;
  f.packet.origin_time_s = f.packet.observation_time_s = f.packet.publish_time_s = f.packet.receive_time_s = origin;
  f.packet.sequence = 2;
  for (std::size_t k = 0; k < f.packet.points.size(); ++k) {
    f.packet.points[k].mean.relative_time_s = static_cast<double>(k + 10) / 200.;
  }
  auto first = f.packet.points.front(); first.mean.relative_time_s = 0.;
  f.packet.points.insert(f.packet.points.begin(), first);
  auto tail = f.packet.points.back(); tail.mean.relative_time_s = 1.;
  f.packet.points.push_back(tail);
  for (std::size_t k = 0; k < f.request.points.size(); ++k) {
    f.request.points[k] = {k == 0 ? actual : origin + static_cast<double>(k + 10) / 200., k + 1};
  }
  auto & u = f.request.initial; u.now_s = u.execution_anchor_time_s = u.interval_begin_s = u.interval_end_s = actual;
  u.point_index = 1; f.request.holds[0].end_s = f.request.points.back().time_s;
  f.request.terminal_interval_begin_s = f.request.holds[0].end_s;
  ASSERT_EQ(f.guard.ingest(f.packet, origin), ContactPredictionStatus::kAccepted);
  u.expected_generation = f.guard.generation(); u.source_sequence = f.packet.sequence;
  const auto r = f.build(); ASSERT_TRUE(r.plan) << r.coverage.reason;
  EXPECT_EQ(r.plan->cells.size(), 10u); EXPECT_EQ(r.plan->begin_s, actual);
  EXPECT_NE(actual, origin + f.packet.points[1].mean.relative_time_s);
  EXPECT_EQ(f.packet.points[1].mean.relative_time_s, .05);
}
}  // namespace
}  // namespace aruco_precision_landing_cpp

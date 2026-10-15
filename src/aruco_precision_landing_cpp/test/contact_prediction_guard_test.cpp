// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include "aruco_precision_landing_cpp/contact_prediction_guard.hpp"

namespace aruco_precision_landing_cpp
{
namespace
{
using Status = ContactPredictionStatus;
using Clock = ContactPredictionClock;
using Scope = ContactPredictionScope;
using Purpose = ContactPredictionPurpose;
using Frame = ContactPredictionFrame;

ContactPredictionPacket packet()
{
  ContactPredictionPacket p;
  p.epoch = 7; p.sequence = 1; p.clock = Clock::kSynthetic; p.position_frame = Frame::kLocalNed;
  p.observation_time_s = p.origin_time_s = p.publish_time_s = p.receive_time_s = 1000.0;
  p.maximum_observation_age_s = p.maximum_transport_age_s = 0.25;
  p.prediction_valid = true; p.artifact_id = "KNOWN_SYNTHETIC_DEVELOPMENT";
  p.artifact_sha256 = std::string(64, 'a'); p.deck_motion = {5.0, 2.0, 3.0, 1.0};
  for (auto & q : p.channels) {q = {Scope::kKnownSyntheticDeterministic, 1.0};}
  for (double t : {0.0, 0.5, 1.0}) {
    ContactPredictionPoint point; point.mean.relative_time_s = t;
    point.mean.orientation_deck_to_ned = Eigen::Quaterniond{0.0, 1.0, 0.0, 0.0};
    point.required_channels = 0x0f; p.points.push_back(point);
  }
  return p;
}

ContactPredictionUse use(const ContactPredictionGuard & guard, const ContactPredictionPacket & p)
{
  ContactPredictionUse u;
  u.epoch = p.epoch; u.clock = p.clock; u.expected_generation = guard.generation();
  u.source_sequence = p.sequence; u.point_index = 1; u.now_s = 1000.0;
  u.execution_anchor_time_s = u.interval_begin_s = u.interval_end_s = 1000.5;
  u.execution.parameters = TerminalNominalModel::synthetic_development_parameters();
  u.execution.state.position_com_ned_m = {0.02, -0.01, -0.202};
  u.execution.control.collective_thrust_n = 14.715; u.execution.previous_control = u.execution.control;
  u.execution.uav_motion = {5.0, 20.0, 3.0, 4.0};
  return u;
}

void absent(const ContactPredictionUseResult & r, Status status)
{
  EXPECT_EQ(r.status, status) << r.reason;
  EXPECT_FALSE(r.contact_input.has_value()); EXPECT_FALSE(r.runtime_qualified);
  EXPECT_FALSE(r.margins.valid); EXPECT_FALSE(r.margins.feasible);
  EXPECT_TRUE(r.margins.path_lower.array().isNaN().all());
  EXPECT_TRUE(r.margins.terminal_lower.array().isNaN().all());
}

TEST(ContactPredictionGuard, AcceptedLocalInputActuallyInvokesContactCore)
{
  ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
  auto p = packet(); std::string reason = "old";
  ASSERT_EQ(g.ingest(p, 1000.0, &reason), Status::kAccepted); EXPECT_TRUE(reason.empty());
  const auto r = g.prepare(use(g, p)); ASSERT_EQ(r.status, Status::kAccepted) << r.reason;
  ASSERT_TRUE(r.contact_input); EXPECT_TRUE(r.margins.valid); EXPECT_TRUE(r.margins.feasible);
  EXPECT_FALSE(r.runtime_qualified); EXPECT_EQ(r.source_sequence, 1U); EXPECT_EQ(r.generation, g.generation());
}

TEST(ContactPredictionGuard, FrozenBodyOriginAddedOnceAndVelocityRemainsInertial)
{
  ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
  auto p = packet(); p.position_frame = Frame::kFrozenUavBodyOriginNed;
  p.frozen_origin = {{100.0, -200.0, 10.0}, 0.0, 1000.0, 7, Clock::kSynthetic, true};
  for (auto & point : p.points) {point.mean.velocity_ned_mps = {0.12, -0.03, 0.0};}
  ASSERT_EQ(g.ingest(p, 1000), Status::kAccepted);
  auto u = use(g, p); u.execution.state.position_com_ned_m += p.frozen_origin.position_body_origin_ned_m;
  u.execution.state.velocity_com_ned_mps = {0.12, -0.03, 0.0};
  const auto r = g.prepare(u); ASSERT_EQ(r.status, Status::kAccepted) << r.reason;
  EXPECT_LT((r.contact_input->deck.position_ned_m - p.frozen_origin.position_body_origin_ned_m).norm(), 1e-14);
  EXPECT_EQ(r.contact_input->deck.velocity_ned_mps, p.points[1].mean.velocity_ned_mps);
  EXPECT_TRUE(r.margins.feasible);
}

TEST(ContactPredictionGuard, AngularNedToDeckBallIncludesOrientationUncertainty)
{
  ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
  auto p = packet();
  for (auto & point : p.points) {
    point.mean.orientation_deck_to_ned = Eigen::Quaterniond(Eigen::AngleAxisd(0.31, Eigen::Vector3d{1, 2, -1}.normalized()));
    point.mean.angular_velocity_ned_radps = {0.1, -0.2, 0.3};
    point.error.orientation_rad = 0.01; point.error.angular_velocity_ned_radps = 0.002;
  }
  ASSERT_EQ(g.ingest(p, 1000), Status::kAccepted);
  auto r = g.prepare(use(g, p)); ASSERT_EQ(r.status, Status::kAccepted) << r.reason;
  EXPECT_GT(r.contact_input->deck_error.angular_velocity_radps, 0.002);
  EXPECT_NEAR(r.contact_input->deck.angular_velocity_deck_radps.norm(), std::sqrt(0.14), 1e-14);
}

TEST(ContactPredictionGuard, FrozenOriginRadiusOnlyTightensPointMargins)
{
  auto p = packet(); p.position_frame = Frame::kFrozenUavBodyOriginNed;
  p.frozen_origin = {{0, 0, 0}, 0.0, 1000, 7, Clock::kSynthetic, true};
  ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
  ASSERT_EQ(g.ingest(p, 1000), Status::kAccepted); const auto a = g.prepare(use(g, p));
  p.sequence = 2; p.frozen_origin.position_error_m = 0.001;
  ASSERT_EQ(g.ingest(p, 1000), Status::kAccepted); const auto b = g.prepare(use(g, p));
  ASSERT_TRUE(a.contact_input && b.contact_input); EXPECT_EQ(b.contact_input->deck_error.position_m, 0.001);
  EXPECT_LE((b.margins.terminal_lower-a.margins.terminal_lower).maxCoeff(), 0.0);
}

TEST(ContactPredictionGuard, OldHeuristicTrustedFlagCannotRescueMissingQualification)
{
  auto p = packet(); for (auto & point : p.points) {point.mean.trusted = true;}
  p.channels[2].scope = Scope::kNotCalibrated;
  ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
  EXPECT_EQ(g.ingest(p, 1000), Status::kNotCalibrated); absent(g.prepare(use(g, p)), Status::kNoPrediction);
}

TEST(ContactPredictionGuard, FullIntervalClockAndContactTimeErrorsArePropagated)
{
  auto p = packet(); ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
  ASSERT_EQ(g.ingest(p, 1000), Status::kAccepted);
  auto u = use(g, p); u.interval_begin_s -= 0.0005; u.interval_end_s += 0.0005;
  u.relative_clock_error_s = 0.0001; u.contact_time_error_s = 0.0002;
  const auto r = g.prepare(u); ASSERT_EQ(r.status, Status::kAccepted) << r.reason;
  ASSERT_TRUE(r.contact_input); EXPECT_NEAR(r.contact_input->time_error_s, 0.0008, 1e-12);
  EXPECT_GT(r.margins.position_error_bounds_m.minCoeff(), 0.0);
}

TEST(ContactPredictionGuard, EveryRequiredChannelHZeroRejects)
{
  for (int k = 0; k < 4; ++k) {
    auto p = packet(); p.channels[k].trusted_horizon_s = 0.0;
    ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
    EXPECT_EQ(g.ingest(p, 1000), Status::kNotCalibrated); absent(g.prepare(use(g, p)), Status::kNoPrediction);
  }
}

TEST(ContactPredictionGuard, EveryRequiredChannelNextafterHorizonBoundaryRejects)
{
  for (int k = 0; k < 4; ++k) {
    auto p = packet(); p.channels[k].trusted_horizon_s = std::nextafter(1.0, 0.0);
    ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
    ASSERT_EQ(g.ingest(p, 1000), Status::kAccepted);
    auto u = use(g, p); u.point_index = 2; u.execution_anchor_time_s = u.interval_begin_s = u.interval_end_s = 1001;
    absent(g.prepare(u), Status::kUntrustedHorizon);
  }
}

TEST(ContactPredictionGuard, PointCoverageCannotBeExtendedByLargeDeclaredH)
{
  auto p = packet(); for (auto & q : p.channels) {q.trusted_horizon_s = 2.0;}
  ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
  ASSERT_EQ(g.ingest(p, 1000), Status::kAccepted);
  auto u = use(g, p); u.point_index = 2; u.execution_anchor_time_s = u.interval_begin_s = 1001; u.interval_end_s = 1001.01;
  absent(g.prepare(u), Status::kUntrustedHorizon);
}

TEST(ContactPredictionGuard, TimeResidualMustFitBothSidesOfTrustedCoverage)
{
  auto p = packet(); ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
  ASSERT_EQ(g.ingest(p, 1000), Status::kAccepted);
  auto u = use(g, p); u.point_index = 0; u.execution_anchor_time_s = u.interval_begin_s = u.interval_end_s = 1000;
  u.contact_time_error_s = 1e-4; absent(g.prepare(u), Status::kUntrustedHorizon);
  u.point_index = 2; u.execution_anchor_time_s = u.interval_begin_s = u.interval_end_s = 1001;
  absent(g.prepare(u), Status::kUntrustedHorizon);
}

TEST(ContactPredictionGuard, TailOrOodClearsPreviousPacketAndFreshSequenceCanRecover)
{
  auto p = packet(); ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
  ASSERT_EQ(g.ingest(p, 1000), Status::kAccepted);
  p.sequence = 2; p.tail_or_ood = true; EXPECT_EQ(g.ingest(p, 1000), Status::kTailOrOod);
  absent(g.prepare(use(g, p)), Status::kNoPrediction);
  p.sequence = 3; p.tail_or_ood = false; EXPECT_EQ(g.ingest(p, 1000), Status::kAccepted);
}

TEST(ContactPredictionGuard, StaleObservationOrTransportAtIngestRejects)
{
  for (bool observation : {false, true}) {
    auto p = packet();
    if (observation) {p.observation_time_s = 999.5;} else {p.maximum_transport_age_s = 0.0;}
    ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
    EXPECT_EQ(g.ingest(p, 1000.01), Status::kStale); auto u = use(g, p); u.now_s = 1000.01;
    absent(g.prepare(u), Status::kNoPrediction);
  }
}

TEST(ContactPredictionGuard, LaterUseAgeAndClockErrorCannotBeRescuedByShorteningH)
{
  auto p = packet(); ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
  ASSERT_EQ(g.ingest(p, 1000), Status::kAccepted);
  auto u = use(g, p); u.now_s = 1000.25; u.relative_clock_error_s = 1e-6;
  absent(g.prepare(u), Status::kStale);
  u.now_s = 1000.26; u.point_index = 0; u.interval_begin_s = u.interval_end_s = 1000.26;
  u.execution_anchor_time_s = 1000; absent(g.prepare(u), Status::kStale);
}

TEST(ContactPredictionGuard, ExactBinaryAgeBoundaryPassesAndNextafterFails)
{
  auto p = packet(); ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
  ASSERT_EQ(g.ingest(p, 1000), Status::kAccepted);
  auto u = use(g, p); u.now_s = 1000.25; EXPECT_EQ(g.prepare(u).status, Status::kAccepted);
  u.now_s = std::nextafter(1000.25, 1001.0); absent(g.prepare(u), Status::kStale);
}

TEST(ContactPredictionGuard, FutureOrRegressedPacketTimeLatchesClockFaultUntilReset)
{
  for (int k = 0; k < 5; ++k) {
    auto p = packet(); ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
    ASSERT_EQ(g.ingest(p, 1000), Status::kAccepted); auto bad = p; bad.sequence = 2;
    if (k == 0) {bad.observation_time_s = 1001;}
    if (k == 1) {bad.publish_time_s = 999;}
    if (k == 2) {bad.receive_time_s = 999;}
    if (k == 3) {bad.receive_time_s = 1001;}
    if (k == 4) {bad.origin_time_s = std::numeric_limits<double>::quiet_NaN();}
    EXPECT_EQ(g.ingest(bad, 1000), Status::kClockFault);
    EXPECT_EQ(g.ingest(p, 1000), Status::kClockFault); g.reset(7, Clock::kSynthetic);
    EXPECT_EQ(g.ingest(p, 1000), Status::kAccepted);
  }
}

TEST(ContactPredictionGuard, PrepareClockRegressionClearsCacheAndLatches)
{
  auto p = packet(); ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
  ASSERT_EQ(g.ingest(p, 1000), Status::kAccepted); auto u = use(g, p); u.now_s = 999;
  absent(g.prepare(u), Status::kClockFault); p.sequence = 2;
  EXPECT_EQ(g.ingest(p, 1000), Status::kClockFault);
  g.reset(7, Clock::kSynthetic); EXPECT_EQ(g.ingest(p, 1000), Status::kAccepted);
}

TEST(ContactPredictionGuard, PacketAndRequestEpochDomainMismatchLatches)
{
  for (bool in_packet : {false, true}) {
    auto p = packet(); ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
    if (in_packet) {p.epoch = 8; EXPECT_EQ(g.ingest(p, 1000), Status::kClockFault);}
    else {ASSERT_EQ(g.ingest(p, 1000), Status::kAccepted); auto u = use(g, p); u.clock = Clock::kRos;
      absent(g.prepare(u), Status::kClockFault);}
    EXPECT_EQ(g.ingest(packet(), 1000), Status::kClockFault);
  }
}

TEST(ContactPredictionGuard, SequenceDuplicatesClearAndNewSequenceBindsNewWitness)
{
  auto p = packet(); ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
  ASSERT_EQ(g.ingest(p, 1000), Status::kAccepted); auto old = use(g, p);
  EXPECT_EQ(g.ingest(p, 1000), Status::kSequenceRegression); absent(g.prepare(old), Status::kNoPrediction);
  p.sequence = 2; ASSERT_EQ(g.ingest(p, 1000), Status::kAccepted);
  absent(g.prepare(old), Status::kPredictionChanged); EXPECT_EQ(g.prepare(use(g, p)).status, Status::kAccepted);
}

TEST(ContactPredictionGuard, DeepCopyPreventsCallerMutatingAcceptedPrediction)
{
  auto p = packet(); ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
  ASSERT_EQ(g.ingest(p, 1000), Status::kAccepted); auto u = use(g, p); const auto before = g.prepare(u);
  p.points[1].mean.position_ned_m = {1e9, -1e9, 0}; p.channels[2].scope = Scope::kNotCalibrated;
  const auto after = g.prepare(u); ASSERT_TRUE(before.contact_input && after.contact_input);
  EXPECT_EQ(before.margins.path_lower, after.margins.path_lower);
}

TEST(ContactPredictionGuard, ResetChangesIdentityAndInvalidResetPreservesOldState)
{
  auto p = packet(); ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
  ASSERT_EQ(g.ingest(p, 1000), Status::kAccepted); auto old = use(g, p);
  g.reset(7, Clock::kSynthetic); ASSERT_EQ(g.ingest(p, 1000), Status::kAccepted);
  absent(g.prepare(old), Status::kPredictionChanged); auto current = use(g, p);
  EXPECT_THROW(g.reset(0, Clock::kSynthetic), std::invalid_argument);
  EXPECT_THROW(g.reset(7, Clock::kUnknown), std::invalid_argument);
  EXPECT_THROW(ContactPredictionGuard(0, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic), std::invalid_argument);
  EXPECT_THROW(ContactPredictionGuard(7, Clock::kSynthetic, static_cast<Purpose>(99)), std::invalid_argument);
  EXPECT_EQ(g.prepare(current).status, Status::kAccepted);
}

TEST(ContactPredictionGuard, CompleteSuffixAndRequiredChannelsAreValidated)
{
  for (int k = 0; k < 8; ++k) {
    auto p = packet();
    if (k == 0) {p.points.back().mean.position_ned_m.x() = std::numeric_limits<double>::quiet_NaN();}
    if (k == 1) {p.points.back().required_channels = 0x07;}
    if (k == 2) {p.points.back().mean.relative_time_s = p.points[1].mean.relative_time_s;}
    if (k == 3) {p.points.clear();}
    if (k == 4) {p.points.resize(257);}
    if (k == 5) {p.points.back().mean.orientation_deck_to_ned.x() = 1+1e-9;}
    if (k == 6) {p.points[1].mean.relative_time_s = std::numeric_limits<double>::denorm_min();}
    if (k == 7) {
      p.observation_time_s = p.origin_time_s = p.publish_time_s = p.receive_time_s = 1e308;
      p.points[1].mean.relative_time_s = 1e308; p.points[2].mean.relative_time_s = 1.1e308;
    }
    ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
    EXPECT_EQ(g.ingest(p, p.origin_time_s), Status::kInvalidInput);
    auto u = use(g, p); u.now_s = p.origin_time_s; absent(g.prepare(u), Status::kNoPrediction);
  }
}

TEST(ContactPredictionGuard, InvalidOriginBoundsAndMotionEnvelopesReject)
{
  for (int k = 0; k < 7; ++k) {
    auto p = packet();
    if (k == 0) {p.position_frame = Frame::kFrozenUavBodyOriginNed;}
    if (k == 1) {p.points[1].error.orientation_rad = 3.15;}
    if (k == 2) {p.points[1].error.position_ned_m = -1;}
    if (k == 3) {p.points[1].error.angular_velocity_ned_radps = std::numeric_limits<double>::infinity();}
    if (k == 4) {p.deck_motion.acceleration_mps2 = -1;}
    if (k == 5) {p.points[1].mean.velocity_ned_mps.x() = 6.0;}
    if (k == 6) {p.artifact_sha256 = std::string(64, 'z');}
    ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
    EXPECT_EQ(g.ingest(p, 1000), Status::kInvalidInput);
  }
}

TEST(ContactPredictionGuard, AllPurposeAndChannelScopeCombinationsFailClosed)
{
  for (Purpose purpose : {Purpose::kOfflineKnownSynthetic, Purpose::kRuntime}) {
    for (int combo = 0; combo < 81; ++combo) {
      auto p = packet(); int digits = combo; bool known = true;
      for (auto & q : p.channels) {const int value = digits % 3; digits /= 3;
        q.scope = static_cast<Scope>(value); known = known && value == 1;}
      ContactPredictionGuard g(7, Clock::kSynthetic, purpose);
      const auto status = g.ingest(p, 1000); const bool accepted = purpose == Purpose::kOfflineKnownSynthetic && known;
      EXPECT_EQ(status == Status::kAccepted, accepted);
      const auto r = g.prepare(use(g, p)); EXPECT_FALSE(r.runtime_qualified);
      EXPECT_EQ(r.contact_input.has_value(), accepted);
    }
  }
}

TEST(ContactPredictionGuard, InvalidExecutionAndPrefilledTimeReturnNoPayload)
{
  auto p = packet(); ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
  ASSERT_EQ(g.ingest(p, 1000), Status::kAccepted);
  auto u = use(g, p); u.execution.control.collective_thrust_n = std::numeric_limits<double>::quiet_NaN();
  absent(g.prepare(u), Status::kInvalidInput);
  u = use(g, p); u.execution.time_error_s = 0.01; absent(g.prepare(u), Status::kInvalidInput);
  u = use(g, p); u.relative_clock_error_s = 1e308; u.contact_time_error_s = 1e308;
  absent(g.prepare(u), Status::kInvalidInput);
  u = use(g, p); u.interval_end_s = std::numeric_limits<double>::infinity();
  absent(g.prepare(u), Status::kInvalidInput);
  u = use(g, p); u.relative_clock_error_s = std::numeric_limits<double>::quiet_NaN();
  absent(g.prepare(u), Status::kInvalidInput);
  u = use(g, p); u.execution.deck.desired_contact_position_deck_m.setConstant(std::numeric_limits<double>::quiet_NaN());
  EXPECT_EQ(g.prepare(u).status, Status::kAccepted);
}

TEST(ContactPredictionGuard, ErrorSetsAndTimingGrowWithoutRelaxingMargins)
{
  for (int channel = 0; channel < 6; ++channel) {
    auto p = packet(); ContactPredictionGuard g(7, Clock::kSynthetic, Purpose::kOfflineKnownSynthetic);
    ContactPredictionUseResult last;
    for (int step = 0; step < 20; ++step) {
      p.sequence = step+1; const double radius = step*0.0001;
      double * bounds[]{&p.points[1].error.position_ned_m, &p.points[1].error.velocity_ned_mps,
        &p.points[1].error.orientation_rad, &p.points[1].error.angular_velocity_ned_radps};
      if (channel < 4) {*bounds[channel] = radius;}
      ASSERT_EQ(g.ingest(p, 1000), Status::kAccepted); auto u = use(g, p);
      if (channel == 4) {u.relative_clock_error_s = radius;}
      if (channel == 5) {u.contact_time_error_s = radius;}
      const auto result = g.prepare(u); ASSERT_EQ(result.status, Status::kAccepted) << result.reason;
      if (step > 0) {
        EXPECT_LE((result.margins.path_lower-last.margins.path_lower).maxCoeff(), 1e-14);
        EXPECT_LE((result.margins.terminal_lower-last.margins.terminal_lower).maxCoeff(), 1e-14);
        EXPECT_FALSE(result.margins.feasible && !last.margins.feasible);
      }
      last = result;
    }
  }
}
}  // namespace
}  // namespace aruco_precision_landing_cpp

// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "observed_common_adapter.hpp"
#include "frozen_source_profiles.hpp"
#include "aruco_precision_landing_cpp/motion_predictor.hpp"
#include "../contact_general_window_offline/general_opportunity_input.hpp"
#include <gtest/gtest.h>
#include <cstdlib>
#include <fstream>
#include <iomanip>

namespace aruco_precision_landing_cpp
{
namespace
{
const observed_common::Source & source()
{
  const auto * dir = std::getenv("CONTACT_OBSERVED_EXPORT");
  const auto * proof = std::getenv("CONTACT_OBSERVED_PROOF");
  if (!dir || !proof) {throw std::runtime_error("verified source environment required");}
  static const observed_common::Source data(dir, proof); return data;
}

TEST(ObservedCommonSource, AllFramesMeansBallsEndpointsAndInvalidsRetained)
{
  std::size_t frames = 0, accepted = 0, invalid = 0, dense = 0, endpoints = 0;
  for (int j = 0; j < 5; ++j) {
    const auto & episode = source().episode(j); ASSERT_EQ(episode.size(), 601U);
    for (const auto & f : episode) {
      ++frames; accepted += f.continuous_accepted; invalid += !f.raw_prediction_valid;
      dense += f.dense.size(); endpoints += f.endpoints.size();
      EXPECT_EQ(f.epoch, j + 1U); EXPECT_EQ(f.sequence, f.tick + 1U);
      EXPECT_EQ(f.coarse.size(), f.raw_prediction_valid ? 21U : 0U);
      EXPECT_EQ(f.trusted_horizon, f.continuous_accepted ? 1. : 0.);
    }
  }
  EXPECT_EQ(frames, 3005U); EXPECT_EQ(accepted, 2005U); EXPECT_EQ(invalid, 273U);
  EXPECT_EQ(dense, 403005U); EXPECT_EQ(endpoints, 60100U);
}

TEST(ObservedCommonSource, ActualNonzeroAgeFeedbackOnlyAddsOriginalPointOneLead)
{
  std::ofstream out("source_feedback.csv"); out << std::setprecision(17);
  out << "episode,tick,valid,available,update_status,supported,accepted,observation_age_s,visual_fresh,state_time,state_age,p0x,p0y,p0z,v0x,v0y,v0z,cvx,cvy,cvz,est_present,pred_present,short_loss\n";
  const auto parameters = TerminalNominalModel::synthetic_development_parameters();
  TerminalNominalState x; x.position_com_ned_m = {.04, -.025, -5.};
  TerminalNominalControl u{14.715, Eigen::Vector3d::Zero()}; MotionPredictor predictor(frozen_source_profiles::motion());
  std::size_t nonzero = 0, missing = 0; double wrong_difference = 0.;
  for (int j = 0; j < 5; ++j) {
    for (const auto & f : source().episode(j)) {
      const auto in = observed_common::feedback(f, x, u, parameters, .5, 2.);
      EXPECT_EQ(in.horizontal.tracking.visual_fresh, f.current_visual_fresh);
      const auto & e = in.horizontal.tracking.estimated_state;
      const auto cv = e ? predictor.predict(*e, in.estimator_state_age_s) : std::nullopt;
      if (!f.raw_prediction_valid) {EXPECT_FALSE(e); EXPECT_FALSE(in.horizontal.prediction); ++missing;}
      else {
        ASSERT_TRUE(e); ASSERT_TRUE(cv); EXPECT_EQ(e->sample_time_s, f.origin_time); EXPECT_EQ(in.estimator_state_age_s, 0.);
        EXPECT_EQ(e->covariance.cwiseAbs().maxCoeff(), 0.);
        EXPECT_LE((cv->position_ned - (f.coarse[0].p + .1 * f.coarse[0].v)).norm(), 1e-12);
        EXPECT_EQ(in.horizontal.prediction->observation_age_s, f.raw_observation_age);
        if (f.raw_observation_age > 0.) {
          ++nonzero; EXPECT_FALSE(in.horizontal.tracking.visual_fresh);
          const auto wrong = predictor.predict(*e, f.raw_observation_age); ASSERT_TRUE(wrong);
          wrong_difference = std::max(wrong_difference, (wrong->position_ned - cv->position_ned).norm());
        }
      }
      out << f.episode << ',' << f.tick << ',' << f.raw_prediction_valid << ',' << f.observation.available << ',' << f.update_status
        << ',' << f.supported << ',' << f.continuous_accepted << ',' << f.quality_observation_age.value_or(-1.) << ','
        << in.horizontal.tracking.visual_fresh << ',' << (e ? e->sample_time_s : 0.) << ',' << in.estimator_state_age_s;
      for (const auto & v : {e ? e->position_ned : Eigen::Vector3d::Zero().eval(), e ? e->velocity_ned : Eigen::Vector3d::Zero().eval(), cv ? cv->position_ned : Eigen::Vector3d::Zero().eval()}) {
        for (int k = 0; k < 3; ++k) {out << ',' << v[k];}
      }
      out << ',' << bool(e) << ',' << bool(in.horizontal.prediction) << ',' << in.short_visual_loss << '\n';
    }
  }
  EXPECT_EQ(missing, 273U); EXPECT_EQ(nonzero, 442U); EXPECT_GT(wrong_difference, .001);
}

TEST(ObservedCommonSource, JointPacketMapsOriginalFramePurposeEpochAndAllTwentyEndpoints)
{
  const auto parameters = TerminalNominalModel::synthetic_development_parameters();
  TerminalNominalState x; x.position_com_ned_m = {.04, -.025, -5.};
  TerminalNominalControl u{14.715, Eigen::Vector3d::Zero()};
  std::ofstream out("source_mapping.csv"); out << std::setprecision(17);
  out << "episode,tick,accepted,guard_status,opportunity_status,opportunities,points,known_synthetic,epoch,sequence,initial_min_margin,initial_min_index,fixture_status,fixture_opportunities,exact_coverage_endpoints\n";
  for (int j = 0; j < 5; ++j) {
    for (const auto & f : source().episode(j)) {
      const auto input = observed_common::forecast(f, source(), x, u, parameters, 1);
      EXPECT_FALSE(input.forecast.request.trajectory.known_synthetic); EXPECT_EQ(input.terminal_times_s.size(), 20U);
      ContactPredictionGuard guard(f.epoch, ContactPredictionClock::kSynthetic,
        ContactPredictionPurpose::kOfflineSimulationJoint, observed_common::kDerivedProofSha);
      const auto status = guard.ingest(input.forecast.packet, f.origin_time);
      const auto opportunities = generate_contact_opportunities(input, f.origin_time,
        ContactPredictionPurpose::kOfflineSimulationJoint, observed_common::kDerivedProofSha);
      std::vector<double> covered;
      // 原绝对时间覆盖谓词逐值保留；1s尾点的浮点抵消不能通过延长H重新纳入。
      if (f.continuous_accepted) {
        for (const double time : input.terminal_times_s) {
          const bool exact_source = std::any_of(input.forecast.points.begin(), input.forecast.points.end(),
            [time](const auto & p) {return p.time_s == time;});
          if (exact_source && time > f.origin_time && time - f.origin_time <= f.trusted_horizon) {covered.push_back(time);}
        }
      }
      double minimum = 0.; int minimum_index = -1;
      ContactOpportunityInput fixture;
      if (f.raw_prediction_valid) {
        Eigen::Matrix<double, 39, 1> margins;
        ASSERT_TRUE(TerminalNominalModel::path_margins(x, u, u,
          input.forecast.request.trajectory.nodes.front(), parameters, &margins));
        Eigen::Index index = 0; minimum = margins.minCoeff(&index); minimum_index = static_cast<int>(index);
        // 仅I/O数学fixture：按当前估计构造甲板中心上方1m状态，不改变原fixed-5m拒绝输入或actual mission。
        TerminalNominalState centered;
        centered.position_com_ned_m = f.coarse[0].p + f.coarse[0].q * Eigen::Vector3d(0., 0., 1.);
        centered.velocity_com_ned_mps = f.coarse[0].v;
        centered.orientation_body_frd_to_ned = f.coarse[0].q * Eigen::Quaterniond(0., 1., 0., 0.);
        const auto centered_input = observed_common::forecast(f, source(), centered, u, parameters, 1);
        fixture = generate_contact_opportunities(centered_input, f.origin_time,
          ContactPredictionPurpose::kOfflineSimulationJoint, observed_common::kDerivedProofSha);
      }
      if (f.continuous_accepted) {
        EXPECT_EQ(status, ContactPredictionStatus::kAccepted);
        if (minimum < 0.) {
          EXPECT_EQ(opportunities.status, ContactPredictionStatus::kInvalidInput);
          EXPECT_TRUE(opportunities.times_s.empty());
          EXPECT_EQ(opportunities.reason, "invalid current opportunity input: initial fixed state/control violates frozen hard path geometry/bounds");
        } else {
          EXPECT_EQ(opportunities.status, ContactPredictionStatus::kAccepted) << opportunities.reason;
          EXPECT_EQ(opportunities.times_s, covered);
        }
        EXPECT_EQ(fixture.status, ContactPredictionStatus::kAccepted) << fixture.reason;
        EXPECT_EQ(fixture.times_s, covered); EXPECT_EQ(input.forecast.packet.points.size(), 201U);
        for (int k = 0; k <= 20; ++k) {
          const auto & node = input.forecast.request.trajectory.nodes[k];
          EXPECT_EQ(node.angular_velocity_deck_radps, f.coarse[k].q.toRotationMatrix().transpose() * f.coarse[k].w);
        }
      } else {EXPECT_NE(status, ContactPredictionStatus::kAccepted); EXPECT_NE(opportunities.status, ContactPredictionStatus::kAccepted);}
      out << f.episode << ',' << f.tick << ',' << f.continuous_accepted << ',' << int(status) << ',' << int(opportunities.status)
        << ',' << opportunities.times_s.size() << ',' << input.forecast.packet.points.size() << ",0," << f.epoch << ',' << f.sequence
        << ',' << minimum << ',' << minimum_index << ',' << int(fixture.status) << ',' << fixture.times_s.size() << ',' << covered.size() << '\n';
    }
  }
}

TEST(ObservedCommonSource, UnknownProofAndFrozenHoldWithoutTracker)
{
  EXPECT_THROW(observed_common::Source(std::getenv("CONTACT_OBSERVED_EXPORT"), std::string(64, 'a')), std::runtime_error);
  const auto parameters = TerminalNominalModel::synthetic_development_parameters();
  TerminalNominalState x; x.position_com_ned_m = {.04, -.025, -5.};
  TerminalNominalControl u{14.715, Eigen::Vector3d::Zero()};
  for (const auto mode : {TrackingControlMode::kPredictedPositionVelocityFeedforward,
    TrackingControlMode::kRelativeMpc, TrackingControlMode::kPredictionInformedReferenceMpc})
  {
    FrozenBaselineVerticalTask task(mode, true, true);
    auto first = observed_common::feedback(source().episode(0)[0], x, u, parameters, .5, 2.);
    const auto a = task.update(first); ASSERT_TRUE(a.setpoint);
    auto no_tracker = observed_common::feedback(source().episode(0)[1], x, u, parameters, .5, 2.);
    no_tracker.horizontal.tracking.estimated_state.reset(); no_tracker.horizontal.prediction.reset();
    no_tracker.horizontal.tracking.visual_fresh = false;
    const auto b = task.update(no_tracker); ASSERT_TRUE(b.setpoint); EXPECT_TRUE(b.held_latest_position);
    for (int k = 0; k < 3; ++k) {EXPECT_TRUE(std::isnan(b.setpoint->velocity[k])); EXPECT_TRUE(std::isnan(b.setpoint->acceleration[k]));}
  }
}
}  // namespace
}  // namespace aruco_precision_landing_cpp

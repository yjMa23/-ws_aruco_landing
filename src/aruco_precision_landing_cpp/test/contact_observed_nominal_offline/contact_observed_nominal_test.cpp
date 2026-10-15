// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include "simulation_joint_input.hpp"
#include "general_opportunity_input.hpp"
#include "terminal_nmpc_snapshot.hpp"

using namespace aruco_precision_landing_cpp;
namespace
{
using Purpose = ContactPredictionPurpose;
using Status = ContactPredictionStatus;
constexpr Purpose kNominal = Purpose::kOfflineObservedNominal;
std::string proof() {return ContactPredictionGuard::kSimulationJointDerivedProofSha256;}
ContactPredictionGuard guard(Purpose purpose = kNominal)
{return {1, ContactPredictionClock::kSynthetic, purpose, proof()};}
Eigen::Vector4d ball(const ContactRigidBodyErrorBounds & b)
{return {b.position_m, b.velocity_mps, b.orientation_rad, b.angular_velocity_radps};}
Eigen::Matrix<double, 90, 1> packed(const ContactUncertaintyInput & c)
{
  Eigen::Matrix<double, 90, 1> row;
  row << TerminalNominalModel::pack_state(c.state), TerminalNominalModel::pack_control(c.control),
    TerminalNominalModel::pack_control(c.previous_control), TerminalNominalModel::pack_deck_node(c.deck),
    TerminalNominalModel::pack_parameters(c.parameters), ball(c.uav), ball(c.deck_error),
    c.thrust_error_n, c.previous_thrust_error_n, c.previous_rate_error_radps, c.time_error_s,
    c.uav_motion.speed_mps, c.uav_motion.acceleration_mps2, c.uav_motion.angular_speed_radps,
    c.uav_motion.angular_acceleration_radps2, c.deck_motion.speed_mps, c.deck_motion.acceleration_mps2,
    c.deck_motion.angular_speed_radps, c.deck_motion.angular_acceleration_radps2;
  return row;
}
std::ofstream fresh(const std::string & path)
{
  if (std::filesystem::exists(path)) {throw std::runtime_error("refuse existing evidence: " + path);}
  std::ofstream out(path); out.exceptions(std::ios::failbit | std::ios::badbit);
  out << std::setprecision(17); return out;
}
ContactTerminalContext context(const ContactTerminalCandidateInput & in)
{return {in.initial, *in.request.fixed_terminal_time_s, in.thrust_error_n, in.rate_error_radps, in.request.request_sequence};}
}  // namespace
TEST(ObservedNominal, ExplicitPurposeRequiresOriginalRegisteredSource)
{
  EXPECT_NO_THROW(guard());
  EXPECT_THROW(ContactPredictionGuard(1, ContactPredictionClock::kSynthetic, kNominal), std::invalid_argument);
  EXPECT_THROW(ContactPredictionGuard(1, ContactPredictionClock::kRos, kNominal, proof()), std::invalid_argument);
  EXPECT_THROW(ContactPredictionGuard(1, ContactPredictionClock::kSynthetic, kNominal, std::string(64, 'a')), std::invalid_argument);
  EXPECT_THROW(ContactPredictionGuard(1, ContactPredictionClock::kSynthetic, static_cast<Purpose>(4)), std::invalid_argument);
}
TEST(ObservedNominal, SameSourceDifferentEffectivePredictionErrorsWithExecutionAndTimeRetained)
{
  const auto in = simulation_joint_offline::first_actual();
  auto full = guard(Purpose::kOfflineSimulationJoint); auto nominal = guard();
  ASSERT_EQ(full.ingest(in.packet, in.initial.now_s), Status::kAccepted);
  ASSERT_EQ(nominal.ingest(in.packet, in.initial.now_s), Status::kAccepted);
  auto out = fresh("paired_inputs_and_margins.csv");
  out << "mode,index,purpose,statistical_prediction_set_used,time_error_s";
  for (int k = 0; k < 90; ++k) {out << ",input_" << k;}
  for (int k = 0; k < 39; ++k) {out << ",path_" << k;}
  for (int k = 0; k < 42; ++k) {out << ",terminal_" << k;} out << '\n';
  for (int mode = 0; mode < 2; ++mode) {
    for (std::size_t k = 0; k < in.packet.points.size(); ++k) {
      auto use = in.initial; use.point_index = k;
      use.execution_anchor_time_s = use.interval_begin_s = use.interval_end_s = in.points[k].time_s;
      if (mode) {
        use.execution.uav = {.0001, .0001, .0001, .0001};
        use.execution.thrust_error_n = use.execution.previous_thrust_error_n = .001;
        use.execution.previous_rate_error_radps = .0001;
        if (k && k + 1 < in.packet.points.size()) {use.interval_begin_s -= .001; use.interval_end_s += .001;}
      }
      const auto a = full.prepare(use); const auto b = nominal.prepare(use);
      ASSERT_TRUE(a.contact_input) << a.reason; ASSERT_TRUE(b.contact_input) << b.reason;
      ASSERT_TRUE(a.margins.valid); ASSERT_TRUE(b.margins.valid);
      EXPECT_EQ(a.purpose, Purpose::kOfflineSimulationJoint); EXPECT_EQ(b.purpose, kNominal);
      EXPECT_TRUE(a.statistical_prediction_set_used); EXPECT_FALSE(b.statistical_prediction_set_used);
      EXPECT_FALSE(a.runtime_qualified); EXPECT_FALSE(b.runtime_qualified);
      const auto x = packed(*a.contact_input); const auto y = packed(*b.contact_input);
      EXPECT_TRUE(y.segment<4>(74).isZero(0));
      EXPECT_EQ(x.head<74>(), y.head<74>()); EXPECT_EQ(x.tail<12>(), y.tail<12>());
      EXPECT_GE(x[74], ContactPredictionGuard::kSimulationJointMinimumPositionRadiusM);
      EXPECT_TRUE((b.margins.path_lower.array() >= a.margins.path_lower.array()).all());
      EXPECT_TRUE((b.margins.terminal_lower.array() >= a.margins.terminal_lower.array()).all());
      for (const auto * result : {&a, &b}) {
        out << mode << ',' << k << ',' << int(result->purpose) << ',' << result->statistical_prediction_set_used
            << ',' << result->contact_input->time_error_s;
        for (double value : packed(*result->contact_input)) {out << ',' << value;}
        for (double value : result->margins.path_lower) {out << ',' << value;}
        for (double value : result->margins.terminal_lower) {out << ',' << value;} out << '\n';
      }
    }
  }
}
TEST(ObservedNominal, OriginalBallsAndRegisteredDomainAreRequiredBeforeAblation)
{
  for (int k = 0; k < 16; ++k) {
    auto in = simulation_joint_offline::first_actual(); auto & p = in.packet;
    if (k == 0) {for (auto & point : p.points) {point.error.position_ned_m = 0.;}}
    if (k == 1) {p.simulation_domain = ContactPredictionDomain::kUnknown;}
    if (k == 2) {p.artifact_sha256 = std::string(64, 'a');}
    if (k == 3) {p.simulation_qualification_sha256 = std::string(64, 'a');}
    if (k == 4) {p.simulation_derived_proof_sha256 = std::string(64, 'a');}
    if (k == 5) {p.maximum_observation_age_s = .01;}
    if (k == 6) {p.maximum_transport_age_s = .01;}
    if (k == 7) {p.deck_motion.speed_mps += 1.;}
    if (k == 8) {p.tail_or_ood = true;}
    if (k == 9) {p.prediction_valid = false;}
    if (k == 10) {p.points.back().mean.position_ned_m.x() = NAN;}
    if (k == 11) {p.points.back().required_channels = 7;}
    if (k >= 12) {p.channels[k - 12].trusted_horizon_s = 0.;}
    auto g = guard(); EXPECT_NE(g.ingest(p, in.initial.now_s), Status::kAccepted) << k;
    const auto failed = g.prepare(in.initial);
    EXPECT_FALSE(failed.contact_input); EXPECT_EQ(failed.purpose, kNominal);
    EXPECT_FALSE(failed.statistical_prediction_set_used);
  }
}
TEST(ObservedNominal, RuntimeKnownStalenessHorizonAndGenerationDoNotGainQualification)
{
  const auto in = simulation_joint_offline::first_actual();
  for (auto purpose : {Purpose::kRuntime, Purpose::kOfflineKnownSynthetic}) {
    ContactPredictionGuard g(1, ContactPredictionClock::kSynthetic, purpose);
    EXPECT_NE(g.ingest(in.packet, in.initial.now_s), Status::kAccepted);
    EXPECT_FALSE(g.prepare(in.initial).contact_input);
  }
  auto g = guard(); ASSERT_EQ(g.ingest(in.packet, in.initial.now_s), Status::kAccepted);
  auto use = in.initial; use.point_index = 200;
  use.execution_anchor_time_s = use.interval_begin_s = use.interval_end_s = in.points.back().time_s;
  ASSERT_TRUE(g.prepare(use).contact_input);
  use.interval_end_s = std::nextafter(use.interval_end_s, INFINITY);
  EXPECT_EQ(g.prepare(use).status, Status::kUntrustedHorizon);
  use = in.initial; use.now_s = std::nextafter(use.now_s, INFINITY);
  use.execution_anchor_time_s = use.interval_begin_s = use.interval_end_s = use.now_s;
  EXPECT_EQ(g.prepare(use).status, Status::kStale);
  g.reset(1, ContactPredictionClock::kSynthetic);
  ASSERT_EQ(g.ingest(in.packet, in.initial.now_s), Status::kAccepted);
  EXPECT_EQ(g.prepare(in.initial).status, Status::kPredictionChanged);
  use = in.initial; use.expected_generation = g.generation();
  const auto result = g.prepare(use); ASSERT_TRUE(result.contact_input);
  EXPECT_EQ(result.purpose, kNominal); EXPECT_TRUE(ball(result.contact_input->deck_error).isZero(0));
}
TEST(ObservedNominal, SameMeanAndOpportunityEndpointsRemainExact)
{
  const auto in = simulation_joint_offline::first_actual(); ContactWindowInput window; window.forecast = in;
  const auto a = generate_contact_opportunities(window, in.initial.now_s, Purpose::kOfflineSimulationJoint, proof());
  const auto b = generate_contact_opportunities(window, in.initial.now_s, kNominal, proof());
  ASSERT_EQ(a.status, Status::kAccepted); ASSERT_EQ(b.status, Status::kAccepted);
  EXPECT_EQ(a.times_s, b.times_s); EXPECT_EQ(b.times_s.size(), 20U);
  for (int k = 0; k <= 20; ++k) {
    auto node = in.request.trajectory.nodes[k]; const auto & point = in.packet.points[k * 10];
    EXPECT_TRUE(ContactPredictionGuard::mean_matches_deck_node(point, node, kNominal));
    node.angular_velocity_deck_radps.x() = std::nextafter(node.angular_velocity_deck_radps.x(), INFINITY);
    EXPECT_FALSE(ContactPredictionGuard::mean_matches_deck_node(point, node, kNominal));
  }
  const auto missing = generate_contact_opportunities(window, in.initial.now_s, kNominal);
  EXPECT_EQ(missing.status, Status::kScopeNotQualified);
}
TEST(ObservedNominal, DelayDoesNotExtendOriginalAgeZero)
{
  const auto in = simulation_joint_offline::first_actual();
  const ContactAdoptedControl adopted{in.request.previous_control, in.initial.now_s, 1, 1};
  const auto result = prepare_contact_delay_prefix(in, adopted, false, kNominal, proof());
  EXPECT_FALSE(result.future); EXPECT_FALSE(result.reason.empty());
  const auto missing = prepare_contact_delay_prefix(in, adopted, false, kNominal);
  EXPECT_EQ(missing.reason, "unregistered derived proof or purpose");
}
TEST(ObservedNominal, ActualCandidateKeepsSourceAndReportsNumericalOutcomeWithoutPromotingFull)
{
  auto in = simulation_joint_offline::first_actual();
  in.reserve_constraint_margins = in.extrapolate_reservation_increments = true;
  in.use_fixed_step_validated_refinement = in.use_fixed_step_nominal = true;
  for (auto purpose : {Purpose::kOfflineSimulationJoint, kNominal}) {
    ContactTerminalCandidate candidate(1, purpose, proof()); const auto result = candidate.evaluate(in);
    const std::string stem = purpose == kNominal ? "nominal" : "full";
    auto f = fresh(stem + "_evaluation.json"); const auto * w = candidate.view(context(in));
    f << "{\"purpose\":" << int(purpose) << ",\"status\":" << int(result.status) << ",\"reason\":" << std::quoted(result.reason)
      << ",\"elapsed_s\":" << result.elapsed_s << ",\"has_witness\":" << (w ? "true" : "false")
      << ",\"statistical_prediction_set_used\":" << (w ? (w->statistical_prediction_set_used ? "true" : "false") : "null")
      << ",\"commands\":0,\"plant_advances\":0,\"landing_success\":null,\"real_H_s\":0}";
    terminal_nmpc_replay::Snapshot snapshot; snapshot.request = in.request;
    terminal_nmpc_replay::write_snapshot_json(stem + "_request.json", snapshot);
    if (candidate.diagnostics()) {terminal_nmpc_replay::write_result_json(stem + "_result.json", *candidate.diagnostics());}
    if (purpose == Purpose::kOfflineSimulationJoint) {
      EXPECT_EQ(result.status, ContactTerminalStatus::kUnreachable); EXPECT_FALSE(w); EXPECT_FALSE(candidate.diagnostics());
      EXPECT_EQ(result.reason, "ROBUST_GAP_NECESSARY_SET_EMPTY");
    } else {
      ASSERT_TRUE(candidate.diagnostics()) << result.reason;
      EXPECT_TRUE(candidate.diagnostics()->solver_called); EXPECT_FALSE(candidate.diagnostics()->candidate);
      if (w) {
        EXPECT_EQ(w->purpose, kNominal); EXPECT_FALSE(w->statistical_prediction_set_used);
        ASSERT_EQ(w->packet.points.size(), in.packet.points.size());
        for (std::size_t k = 0; k < in.packet.points.size(); ++k) {
          EXPECT_EQ(w->packet.points[k].error.position_ned_m, in.packet.points[k].error.position_ned_m);
          EXPECT_EQ(w->packet.points[k].mean.position_ned_m, in.packet.points[k].mean.position_ned_m);
        }
        terminal_nmpc_replay::write_result_json(stem + "_witness.json", w->solve);
        // 原source逐字段保留，独立重放使用同源均值及明确effective名义误差。
        auto source = fresh(stem + "_witness_source.csv");
        source << "index,tau_s,px,py,pz,vx,vy,vz,ax,ay,az,qw,qx,qy,qz,wx,wy,wz,alphax,alphay,alphaz,position_m,velocity_mps,orientation_rad,angular_velocity_radps\n";
        for (std::size_t k = 0; k < w->packet.points.size(); ++k) {
          const auto & point = w->packet.points[k]; const auto & m = point.mean;
          Eigen::Matrix<double, 24, 1> row;
          row << m.relative_time_s, m.position_ned_m, m.velocity_ned_mps, m.acceleration_ned_mps2,
            m.orientation_deck_to_ned.w(), m.orientation_deck_to_ned.x(), m.orientation_deck_to_ned.y(),
            m.orientation_deck_to_ned.z(), m.angular_velocity_ned_radps, m.angular_acceleration_ned_radps2,
            point.error.position_ned_m, point.error.velocity_ned_mps, point.error.orientation_rad,
            point.error.angular_velocity_ned_radps;
          source << k; for (double value : row) {source << ',' << value;} source << '\n';
        }
        auto out = fresh(stem + "_rollout.txt"); const auto & coverage = w->rollout.coverage;
        out << int(coverage.status) << ' ' << coverage.valid << ' ' << coverage.path_feasible << ' '
            << coverage.terminal_feasible << ' ' << coverage.runtime_qualified << ' '
            << coverage.formal_roundoff_qualified << ' ' << coverage.cells.size();
        for (double value : coverage.path_lower) {out << ' ' << value;}
        for (double value : coverage.terminal_lower) {out << ' ' << value;}
        for (std::size_t k = 0; k < coverage.cells.size(); ++k) {
          const auto & cell = coverage.cells[k];
          for (double value : cell.path_lower) {out << ' ' << value;}
          for (double value : cell.curvature_mps2) {out << ' ' << value;}
          out << ' ' << cell.enclosing_duration_s;
          for (double value : cell.mean_closure_errors) {out << ' ' << value;}
          const auto & right = w->rollout.plan->cells[k].right.execution;
          for (double value : TerminalNominalModel::pack_state(right.state)) {out << ' ' << value;}
          for (double value : ball(right.uav)) {out << ' ' << value;}
        }
        out << '\n';
      }
      candidate.reset(1); EXPECT_FALSE(candidate.view(context(in)));
    }
  }
}

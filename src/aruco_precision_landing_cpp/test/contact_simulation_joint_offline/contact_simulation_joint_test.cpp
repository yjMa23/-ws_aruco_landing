// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <filesystem>
#include "simulation_joint_input.hpp"
#include "general_opportunity_input.hpp"
#include "terminal_nmpc_snapshot.hpp"

using namespace aruco_precision_landing_cpp;
namespace
{
using Purpose = ContactPredictionPurpose;
using Status = ContactPredictionStatus;
using Scope = ContactPredictionScope;
std::string proof() {return ContactPredictionGuard::kSimulationJointDerivedProofSha256;}
ContactPredictionGuard guard()
{return {1, ContactPredictionClock::kSynthetic, Purpose::kOfflineSimulationJoint, proof()};}
}
TEST(SimulationJoint, OriginalActualMeanAndBallsAreAcceptedInRegisteredOfflineDomain)
{
  const auto in = simulation_joint_offline::first_actual(); auto g = guard(); std::string reason;
  ASSERT_EQ(g.ingest(in.packet, in.initial.now_s, &reason), Status::kAccepted) << reason;
  const auto result = g.prepare(in.initial);
  ASSERT_TRUE(result.contact_input) << result.reason; EXPECT_FALSE(result.runtime_qualified);
  EXPECT_TRUE(result.margins.valid); EXPECT_FALSE(result.margins.feasible);
  EXPECT_EQ(result.contact_input->deck_error.position_m, in.packet.points.front().error.position_ned_m);
}
TEST(SimulationJoint, RegisteredProofIsMandatoryAndCannotAuthorizeRuntimeOrRos)
{
  EXPECT_THROW(ContactPredictionGuard(1, ContactPredictionClock::kSynthetic, Purpose::kOfflineSimulationJoint), std::invalid_argument);
  EXPECT_THROW(ContactPredictionGuard(1, ContactPredictionClock::kSynthetic, Purpose::kOfflineSimulationJoint, std::string(64, 'a')), std::invalid_argument);
  EXPECT_THROW(ContactPredictionGuard(1, ContactPredictionClock::kRos, Purpose::kOfflineSimulationJoint, proof()), std::invalid_argument);
  EXPECT_THROW(ContactTerminalCandidate(1, Purpose::kRuntime), std::invalid_argument);
  EXPECT_THROW(ContactWindowTask(1, {1,.5,.8,1030.,30.,"EXPLICIT_TEST"}, Purpose::kRuntime), std::invalid_argument);
  const auto in = simulation_joint_offline::first_actual();
  ContactPredictionGuard runtime(1, ContactPredictionClock::kSynthetic, Purpose::kRuntime);
  EXPECT_EQ(runtime.ingest(in.packet, in.initial.now_s), Status::kScopeNotQualified);
  auto use = in.initial; use.expected_generation = runtime.generation();
  EXPECT_FALSE(runtime.prepare(use).contact_input);
}
TEST(SimulationJoint, AllFourChannelScopeCombinationsRemainSeparate)
{
  for (int combo = 0; combo < 256; ++combo) {
    auto in = simulation_joint_offline::first_actual(); int digits = combo; bool all_joint = true;
    for (auto & c : in.packet.channels) {const int digit = digits % 4; digits /= 4;
      c.scope = static_cast<Scope>(digit); all_joint = all_joint && digit == 3;}
    auto g = guard(); EXPECT_EQ(g.ingest(in.packet, in.initial.now_s) == Status::kAccepted, all_joint) << combo;
    ContactPredictionGuard known(1, ContactPredictionClock::kSynthetic, Purpose::kOfflineKnownSynthetic);
    EXPECT_NE(known.ingest(in.packet, in.initial.now_s), Status::kAccepted);
    ContactPredictionGuard runtime(1, ContactPredictionClock::kSynthetic, Purpose::kRuntime);
    EXPECT_NE(runtime.ingest(in.packet, in.initial.now_s), Status::kAccepted);
  }
}
TEST(SimulationJoint, DomainProofArtifactCapsAgeAndHBoundariesFailClosed)
{
  for (int k = 0; k < 15; ++k) {
    auto in = simulation_joint_offline::first_actual(); auto & p = in.packet;
    if (k == 0) {p.simulation_domain = ContactPredictionDomain::kUnknown;}
    if (k == 1) {p.simulation_qualification_sha256 = std::string(64, 'a');}
    if (k == 2) {p.simulation_derived_proof_sha256 = std::string(64, 'a');}
    if (k == 3) {p.artifact_sha256 = std::string(64, 'a');}
    if (k == 4) {p.maximum_observation_age_s = .01;}
    if (k == 5) {p.maximum_transport_age_s = .01;}
    if (k == 6) {p.deck_motion.speed_mps += 1.;}
    if (k == 7) {p.tail_or_ood = true;}
    if (k == 8) {p.points.back().mean.position_ned_m.x() = NAN;}
    if (k == 9) {p.points.back().required_channels = 7;}
    if (k >= 10 && k < 14) {p.channels[k - 10].trusted_horizon_s = 0.;}
    if (k == 14) {p.channels[0].trusted_horizon_s = std::nextafter(1., INFINITY);}
    auto g = guard(); EXPECT_NE(g.ingest(p, in.initial.now_s), Status::kAccepted) << k;
    EXPECT_FALSE(g.prepare(in.initial).contact_input) << k;
  }
  auto in = simulation_joint_offline::first_actual(); auto g = guard();
  ASSERT_EQ(g.ingest(in.packet, in.initial.now_s), Status::kAccepted);
  auto use = in.initial; use.point_index = 200; use.execution_anchor_time_s = use.interval_begin_s = use.interval_end_s = *in.request.fixed_terminal_time_s;
  ASSERT_TRUE(g.prepare(use).contact_input);
  use.interval_end_s = std::nextafter(use.interval_end_s, INFINITY);
  EXPECT_EQ(g.prepare(use).status, Status::kUntrustedHorizon);
  ++in.packet.sequence; in.packet.observation_time_s = std::nextafter(in.packet.origin_time_s, -INFINITY);
  EXPECT_NE(g.ingest(in.packet, in.initial.now_s), Status::kAccepted);
}
TEST(SimulationJoint, ActualInverseExactIdentityPreservesNedInputAndRejectsNodeUlp)
{
  const auto in = simulation_joint_offline::first_actual(); int old_roundtrip_failures = 0;
  for (int k = 0; k <= 20; ++k) {
    const auto & point = in.packet.points[k * 10]; auto node = in.request.trajectory.nodes[k];
    EXPECT_TRUE(ContactPredictionGuard::mean_matches_deck_node(point, node, Purpose::kOfflineSimulationJoint));
    if (!ContactPredictionGuard::mean_matches_deck_node(point, node, Purpose::kOfflineKnownSynthetic)) {++old_roundtrip_failures;}
    node.angular_velocity_deck_radps.x() = std::nextafter(node.angular_velocity_deck_radps.x(), INFINITY);
    EXPECT_FALSE(ContactPredictionGuard::mean_matches_deck_node(point, node, Purpose::kOfflineSimulationJoint));
  }
  EXPECT_EQ(old_roundtrip_failures, 21);
}
TEST(SimulationJoint, FalseKnownEstimatedContractAndCrossDomainFailuresAreExplicit)
{
  auto in = simulation_joint_offline::first_actual(); std::string reason;
  ASSERT_FALSE(in.request.trajectory.known_synthetic);
  ASSERT_TRUE(TerminalNmpcSolver::validate_request(in.request, &reason)) << reason;
  for (int k = 0; k < 5; ++k) {
    auto bad = in.request;
    if (k == 0) {bad.trajectory.known_synthetic = true;}
    if (k == 1) {bad.trajectory.prediction_contract = "EXACT_SYNTHETIC_NODES";}
    if (k == 2) {bad.trajectory.prediction_contract += "x";}
    if (k == 3) {bad.trajectory.evaluation_time_s = std::nextafter(bad.trajectory.source_time_s, INFINITY);}
    if (k == 4) {bad.trajectory.provenance.clear();}
    EXPECT_FALSE(TerminalNmpcSolver::validate_request(bad, &reason)) << k;
  }
  ContactTerminalCandidate known(1);
  EXPECT_EQ(known.evaluate(in).status, ContactTerminalStatus::kInvalidInput);
  EXPECT_FALSE(known.diagnostics());
}
TEST(SimulationJoint, ProofLabelsCannotPromoteTamperedZeroPositionBalls)
{
  auto in = simulation_joint_offline::first_actual();
  for (auto & point : in.packet.points) {point.error.position_ned_m = 0.;}
  auto g = guard(); EXPECT_NE(g.ingest(in.packet, in.initial.now_s), Status::kAccepted);
  EXPECT_FALSE(g.prepare(in.initial).contact_input);
}
TEST(SimulationJoint, ActualFullBallIsExcludedBeforeBackendWithAllEndpointsRetained)
{
  auto in = simulation_joint_offline::first_actual();
  ContactWindowInput window; window.forecast = in;
  const auto opportunities = generate_contact_opportunities(window, in.initial.now_s, Purpose::kOfflineSimulationJoint, proof());
  ASSERT_EQ(opportunities.status, Status::kAccepted); ASSERT_EQ(opportunities.times_s.size(), 20U);
  ContactTerminalCandidate candidate(1, Purpose::kOfflineSimulationJoint, proof());
  const auto result = candidate.evaluate(in);
  EXPECT_EQ(result.status, ContactTerminalStatus::kUnreachable) << result.reason;
  EXPECT_NE(result.reason.find("ROBUST_GAP_NECESSARY_SET_EMPTY"), std::string::npos);
  EXPECT_FALSE(candidate.diagnostics()); EXPECT_FALSE(result.reachability.valid);
  EXPECT_TRUE(std::isnan(result.reachability.radius_upper_m));
}
TEST(SimulationJoint, ActualObservedNodesCanReachNominalBackendWithoutControllerWitness)
{
  const auto in = simulation_joint_offline::first_actual(); TerminalNmpcSolver solver;
  const auto result = solver.solve(in.request, true);
  EXPECT_TRUE(result.solver_called) << result.failure_reason;
  EXPECT_FALSE(in.request.trajectory.known_synthetic);
  ASSERT_FALSE(std::filesystem::exists("nominal_observed_request.json"));
  terminal_nmpc_replay::Snapshot snapshot; snapshot.request = in.request;
  terminal_nmpc_replay::write_snapshot_json("nominal_observed_request.json", snapshot);
  terminal_nmpc_replay::write_result_json("nominal_observed_result.json", result);
  // 该nominal结果未进入binder，统计四球保持原值；不产生witness、命令或plant。
}

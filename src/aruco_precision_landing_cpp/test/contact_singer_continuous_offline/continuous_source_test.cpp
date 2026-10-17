// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "window_probe.hpp"
using namespace aruco_precision_landing_cpp;
namespace sc = singer_continuous;
namespace op = observed_prediction_offline;
namespace
{
ContactWindowInput input(double now = 1000.)
{
  op::Origin o; o.epoch = o.sequence = 1; o.valid = o.supported = true;
  o.observation_time = o.origin_time = o.publish_time = o.receive_time = now;
  o.artifact_sha = sc::kArtifact; o.qualification_sha = sc::kQualification;
  std::vector<op::Mean> c; op::Mean m; m.q = Eigen::Quaterniond(0., 1., 0., 0.);
  for (int j = 0; j <= 20; ++j) {m.tau = j * .05; c.push_back(m);}
  auto p = TerminalNominalModel::synthetic_development_parameters(); TerminalNominalState x; x.position_com_ned_m.z() = -5.;
  TerminalNominalControl u; u.collective_thrust_n = p.mass_kg * p.gravity_mps2;
  return sc::forecast(sc::build(o, c), c, "isolated_source_test", x, u, p, 1);
}
ContactPredictionStatus ingest(const ContactPredictionPacket & p,
  std::string proof = sc::kProof, ContactPredictionPurpose purpose = ContactPredictionPurpose::kOfflineSimulationJoint)
{
  ContactPredictionGuard g(1, ContactPredictionClock::kSynthetic, purpose, proof);
  return g.ingest(p, 1000.);
}
}
TEST(SingerContinuousSource, SharedGuardTrajectoryAndAll20OpportunitiesAcceptSourceOnly)
{
  const auto in = input(); EXPECT_EQ(ingest(in.forecast.packet), ContactPredictionStatus::kAccepted);
  std::string why; EXPECT_TRUE(TerminalSyntheticDeckTrajectory::validate(in.forecast.request.trajectory, 1, &why)) << why;
  const auto r = generate_contact_opportunities(in, 1000., ContactPredictionPurpose::kOfflineSimulationJoint, sc::kProof);
  EXPECT_EQ(r.status, ContactPredictionStatus::kAccepted) << r.reason; EXPECT_EQ(r.times_s.size(), 20u);
}
TEST(SingerContinuousSource, ActualWindowBinderKeepsAllOriginalNecessaryExclusions)
{
  const auto r = sc::probe(input()); EXPECT_EQ(r.state, ContactWindowState::WAIT) << r.reason;
  ASSERT_EQ(r.attempts.size(), 20u); EXPECT_FALSE(r.command); EXPECT_FALSE(r.evidence);
  for (const auto & a : r.attempts) {
    EXPECT_EQ(a.evaluation.status, ContactTerminalStatus::kUnreachable) << a.evaluation.reason;
    EXPECT_EQ(a.evaluation.reason, "ROBUST_GAP_NECESSARY_SET_EMPTY"); EXPECT_FALSE(a.diagnostics);
  }
}
TEST(SingerContinuousSource, MixedOldNewTupleAndOldFloorCannotPass)
{
  auto p = input().forecast.packet;
  p.artifact_sha256 = ContactPredictionGuard::kSimulationJointArtifactSha256;
  EXPECT_EQ(ingest(p), ContactPredictionStatus::kScopeNotQualified);
  p = input().forecast.packet; p.simulation_qualification_sha256 = ContactPredictionGuard::kSimulationJointQualificationSha256;
  EXPECT_EQ(ingest(p), ContactPredictionStatus::kScopeNotQualified);
  p = input().forecast.packet; p.simulation_derived_proof_sha256 = ContactPredictionGuard::kControllerDevelopmentDerivedProofSha256;
  EXPECT_EQ(ingest(p), ContactPredictionStatus::kScopeNotQualified);
  p.artifact_sha256 = ContactPredictionGuard::kSimulationJointArtifactSha256;
  p.simulation_qualification_sha256 = ContactPredictionGuard::kSimulationJointQualificationSha256;
  EXPECT_EQ(ingest(p, ContactPredictionGuard::kControllerDevelopmentDerivedProofSha256), ContactPredictionStatus::kScopeNotQualified);
  EXPECT_DOUBLE_EQ(ContactPredictionGuard::kSimulationJointMinimumPositionRadiusM, .05199825531284588);
}
TEST(SingerContinuousSource, OriginalWireHorizonStaysStrictAcrossExponentBoundary)
{
  auto in = input(1023.15);
  const auto r = generate_contact_opportunities(in, 1023.15, ContactPredictionPurpose::kOfflineSimulationJoint, sc::kProof);
  ASSERT_EQ(r.status, ContactPredictionStatus::kAccepted); EXPECT_EQ(in.terminal_times_s.size(), 20u);
  ASSERT_EQ(r.times_s.size(), 19u); EXPECT_LT(r.times_s.back(), 1024.15);
  EXPECT_GT(1024.15 - 1023.15, 1.);
  const auto original = sc::probe(in); EXPECT_EQ(original.state, ContactWindowState::RECOVER);
  ASSERT_EQ(original.attempts.size(), 20u);
  EXPECT_EQ(original.attempts.back().evaluation.status, ContactTerminalStatus::kPredictionRejected);
  in.terminal_times_s = r.times_s; const auto covered = sc::probe(in);
  EXPECT_EQ(covered.state, ContactWindowState::WAIT); EXPECT_EQ(covered.attempts.size(), 19u);
  EXPECT_FALSE(covered.command); EXPECT_FALSE(covered.evidence);
}
TEST(SingerContinuousSource, EveryNewChannelFloorIsProtected)
{
  for (int j = 0; j < 4; ++j) {
    auto p = input().forecast.packet; auto & b = p.points.front().error;
    if (j == 0) {b.position_ned_m = std::nextafter(sc::kBounds[0].p, 0.);}
    if (j == 1) {b.velocity_ned_mps = std::nextafter(sc::kBounds[0].v, 0.);}
    if (j == 2) {b.orientation_rad = std::nextafter(sc::kBounds[0].r, 0.);}
    if (j == 3) {b.angular_velocity_ned_radps = std::nextafter(sc::kBounds[0].w, 0.);}
    EXPECT_EQ(ingest(p), ContactPredictionStatus::kScopeNotQualified);
  }
}
TEST(SingerContinuousSource, SourceAcceptanceDoesNotOverrideFixedInitialStateGeometry)
{
  auto in = input();
  for (auto & p : in.forecast.packet.points) {p.mean.position_ned_m.x() += 3.;}
  for (auto & n : in.forecast.request.trajectory.nodes) {n.position_ned_m.x() += 3.;}
  EXPECT_EQ(ingest(in.forecast.packet), ContactPredictionStatus::kAccepted);
  const auto r = generate_contact_opportunities(in, 1000., ContactPredictionPurpose::kOfflineSimulationJoint, sc::kProof);
  EXPECT_EQ(r.status, ContactPredictionStatus::kInvalidInput);
  const auto actual = sc::probe(in); EXPECT_EQ(actual.state, ContactWindowState::RECOVER);
  ASSERT_EQ(actual.attempts.size(), 1u); EXPECT_EQ(actual.attempts[0].evaluation.status, ContactTerminalStatus::kInvalidInput);
  EXPECT_FALSE(actual.command); EXPECT_FALSE(actual.evidence);
}
TEST(SingerContinuousSource, RuntimeNominalDeterministicRelabelAndDelayRemainUnqualified)
{
  auto p = input().forecast.packet;
  EXPECT_EQ(ingest(p, "", ContactPredictionPurpose::kRuntime), ContactPredictionStatus::kScopeNotQualified);
  EXPECT_EQ(ingest(p, sc::kProof, ContactPredictionPurpose::kOfflineObservedNominal), ContactPredictionStatus::kScopeNotQualified);
  p.simulation_domain = ContactPredictionDomain::kUnknown;
  p.simulation_qualification_sha256.clear(); p.simulation_derived_proof_sha256.clear();
  for (auto & c : p.channels) {c.scope = ContactPredictionScope::kKnownSyntheticDeterministic;}
  EXPECT_EQ(ingest(p, "", ContactPredictionPurpose::kOfflineKnownSynthetic), ContactPredictionStatus::kScopeNotQualified);
  p = input().forecast.packet; p.observation_time_s -= .001;
  EXPECT_EQ(ingest(p), ContactPredictionStatus::kScopeNotQualified);
  p = input().forecast.packet; p.deck_motion.acceleration_mps2 = 5.00001;
  EXPECT_EQ(ingest(p), ContactPredictionStatus::kScopeNotQualified);
}

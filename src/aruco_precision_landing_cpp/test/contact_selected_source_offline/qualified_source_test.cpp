// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include "window_probe.hpp"
using namespace aruco_precision_landing_cpp;
namespace qs = selected_qualified_source;
namespace pe = process_noise_envelope;
namespace op = observed_prediction_offline;
namespace
{
qs::source::Input sample(int tick)
{
  qs::source::Input in; in.episode="selected-source-unit"; in.seed=7; in.epoch=1;
  in.tick=tick; in.sequence=tick+1; in.origin=1000.+tick*.05; in.available=true;
  in.relative_pose.rotation=Eigen::Quaterniond(0.,1.,0.,0.); return in;
}
qs::Frame frame()
{
  qs::Producer p("selected-source-unit",7,1); qs::Frame f;
  for (int k=0;k<20;++k) {f=p.next(sample(k));} return f;
}
ContactWindowInput input()
{
  const auto f=frame(); auto parameters=TerminalNominalModel::synthetic_development_parameters();
  TerminalNominalState x; x.position_com_ned_m.z()=-5.;
  TerminalNominalControl u; u.collective_thrust_n=parameters.mass_kg*parameters.gravity_mps2;
  return qs::forecast(f,x,u,parameters,1);
}
ContactPredictionStatus ingest(const ContactPredictionPacket & p,
  std::string proof=qs::kProof,ContactPredictionPurpose purpose=ContactPredictionPurpose::kOfflineSimulationJoint)
{
  ContactPredictionGuard guard(1,ContactPredictionClock::kSynthetic,purpose,proof);
  return guard.ingest(p,p.origin_time_s);
}
void record_fixture(const ContactPredictionPacket & packet)
{
  const char * directory=std::getenv("EVIDENCE_DIR"); if (!directory) {return;}
  const std::filesystem::path root(directory);
  if (!std::filesystem::create_directory(root)) {throw std::runtime_error("fresh fixture directory required");}
  std::ofstream bytes(root/"packet.bin",std::ios::binary),meta(root/"packet.json");
  bytes.exceptions(std::ios::badbit|std::ios::failbit);meta.exceptions(std::ios::badbit|std::ios::failbit);
  meta << std::setprecision(17) << "{\"artifact\":\"" << packet.artifact_sha256
       << "\",\"qualification\":\"" << packet.simulation_qualification_sha256 << "\",\"proof\":\""
       << packet.simulation_derived_proof_sha256 << "\",\"epoch\":" << packet.epoch
       << ",\"sequence\":" << packet.sequence << ",\"origin\":" << packet.origin_time_s << "}\n";
  for (const auto & point:packet.points) {
    const auto & m=point.mean;const auto & b=point.error;
    const std::array<double,24> a{m.relative_time_s,m.position_ned_m.x(),m.position_ned_m.y(),m.position_ned_m.z(),
      m.velocity_ned_mps.x(),m.velocity_ned_mps.y(),m.velocity_ned_mps.z(),m.acceleration_ned_mps2.x(),
      m.acceleration_ned_mps2.y(),m.acceleration_ned_mps2.z(),m.orientation_deck_to_ned.w(),m.orientation_deck_to_ned.x(),
      m.orientation_deck_to_ned.y(),m.orientation_deck_to_ned.z(),m.angular_velocity_ned_radps.x(),
      m.angular_velocity_ned_radps.y(),m.angular_velocity_ned_radps.z(),m.angular_acceleration_ned_radps2.x(),
      m.angular_acceleration_ned_radps2.y(),m.angular_acceleration_ned_radps2.z(),
      b.position_ned_m,b.velocity_ned_mps,b.orientation_rad,b.angular_velocity_ned_radps};
    bytes.write(reinterpret_cast<const char *>(a.data()),sizeof(a));
  }
}
}
TEST(SelectedQualifiedSource, OriginalSharedGuardAcceptsNewIdentity)
{
  const auto in=input();record_fixture(in.forecast.packet);
  EXPECT_EQ(ingest(in.forecast.packet),ContactPredictionStatus::kAccepted);
  EXPECT_EQ(in.forecast.packet.points.size(),201u);
}
TEST(SelectedQualifiedSource, RawProducerRemainsH0WithIdenticalMeans)
{
  qs::Producer actual("selected-source-unit",7,1);
  singer_process_noise_calibration_offline::Producer original("selected-source-unit",7,1);
  qs::Frame f;
  for (int k=0;k<20;++k) {
    const auto in=sample(k);f=actual.next(in);const auto raw=original.next(in);
    EXPECT_EQ(f.raw.H,0.);EXPECT_EQ(f.raw.status,raw.status);EXPECT_EQ(f.raw.supported,raw.supported);
    ASSERT_EQ(f.raw.dense.size(),raw.dense.size());
    for (std::size_t j=0;j<raw.dense.size();++j) {EXPECT_EQ(op::difference(f.raw.dense[j],raw.dense[j]),0.);}
  }
  ASSERT_TRUE(f.packet.accepted);EXPECT_EQ(f.packet.trusted_horizon,1.);
  for (int k=0;k<=200;++k) {
    EXPECT_EQ(f.packet.dense[k].error.p,pe::kBounds[k].p);EXPECT_EQ(f.packet.dense[k].error.v,pe::kBounds[k].v);
    EXPECT_EQ(f.packet.dense[k].error.r,pe::kBounds[k].r);EXPECT_EQ(f.packet.dense[k].error.w,pe::kBounds[k].w);
  }
}
TEST(SelectedQualifiedSource, MissingAndRejectedIdentityCannotAcquireH1)
{
  qs::Producer actual("selected-source-unit",7,1),control("selected-source-unit",7,1);
  auto bad=sample(0);bad.epoch=2;EXPECT_THROW(actual.next(bad),std::runtime_error);
  for (int k=0;k<20;++k) {
    auto a=actual.next(sample(k)),b=control.next(sample(k));
    EXPECT_EQ(a.raw.status,b.raw.status);EXPECT_EQ(a.raw.accepted_count,b.raw.accepted_count);
  }
  auto missing=sample(20);missing.available=false;const auto f=actual.next(missing);
  EXPECT_FALSE(f.packet.accepted);EXPECT_EQ(f.packet.trusted_horizon,0.);
  EXPECT_EQ(f.packet.endpoints.size(),20u);EXPECT_TRUE(f.packet.dense.empty());
}
TEST(SelectedQualifiedSource, SharedTrajectoryGeneralAndWindowKeepOriginalGapExclusion)
{
  const auto in=input();std::string why;
  EXPECT_TRUE(TerminalSyntheticDeckTrajectory::validate(in.forecast.request.trajectory,1,&why)) << why;
  const auto opportunities=generate_contact_opportunities(in,in.forecast.initial.now_s,
    ContactPredictionPurpose::kOfflineSimulationJoint,qs::kProof);
  EXPECT_EQ(opportunities.status,ContactPredictionStatus::kAccepted) << opportunities.reason;
  EXPECT_EQ(opportunities.times_s.size(),20u);
  const auto result=qs::probe(in);EXPECT_EQ(result.state,ContactWindowState::WAIT) << result.reason;
  ASSERT_EQ(result.attempts.size(),20u);EXPECT_FALSE(result.command);EXPECT_FALSE(result.evidence);
  for (const auto & attempt:result.attempts) {
    EXPECT_EQ(attempt.evaluation.status,ContactTerminalStatus::kUnreachable);
    EXPECT_EQ(attempt.evaluation.reason,"ROBUST_GAP_NECESSARY_SET_EMPTY");EXPECT_FALSE(attempt.diagnostics);
  }
}
TEST(SelectedQualifiedSource, CrossTupleFloorsAndOtherPurposesStayRejected)
{
  const auto original=input().forecast.packet;
  for (int which=0;which<7;++which) {
    auto packet=original;
    if (which==0) {packet.artifact_sha256=ContactPredictionGuard::kSingerJointArtifactSha256;}
    if (which==1) {packet.simulation_qualification_sha256=ContactPredictionGuard::kSingerJointQualificationSha256;}
    if (which==2) {packet.simulation_derived_proof_sha256=ContactPredictionGuard::kSingerJointDerivedProofSha256;}
    if (which==3) {packet.points.front().error.position_ned_m=std::nextafter(pe::kBounds[0].p,0.);}
    if (which==4) {packet.points.front().error.velocity_ned_mps=std::nextafter(pe::kBounds[0].v,0.);}
    if (which==5) {packet.points.front().error.orientation_rad=std::nextafter(pe::kBounds[0].r,0.);}
    if (which==6) {packet.points.front().error.angular_velocity_ned_radps=std::nextafter(pe::kBounds[0].w,0.);}
    EXPECT_NE(ingest(packet),ContactPredictionStatus::kAccepted);
  }
  EXPECT_EQ(ingest(original,"",ContactPredictionPurpose::kRuntime),ContactPredictionStatus::kScopeNotQualified);
  EXPECT_EQ(ingest(original,qs::kProof,ContactPredictionPurpose::kOfflineObservedNominal),ContactPredictionStatus::kScopeNotQualified);
  auto packet=original;packet.simulation_domain=ContactPredictionDomain::kUnknown;
  packet.simulation_qualification_sha256.clear();packet.simulation_derived_proof_sha256.clear();
  for (auto & c:packet.channels) {c.scope=ContactPredictionScope::kKnownSyntheticDeterministic;}
  EXPECT_EQ(ingest(packet,"",ContactPredictionPurpose::kOfflineKnownSynthetic),ContactPredictionStatus::kScopeNotQualified);
  packet=original;packet.observation_time_s-=.001;EXPECT_NE(ingest(packet),ContactPredictionStatus::kAccepted);
  EXPECT_DOUBLE_EQ(ContactPredictionGuard::kSimulationJointMinimumPositionRadiusM,.05199825531284588);
}

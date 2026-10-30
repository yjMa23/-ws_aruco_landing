// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_prediction_guard_test.cpp"
#include "window_adapter.hpp"

namespace aruco_precision_landing_cpp
{
namespace
{
ContactPredictionPacket bounded_packet()
{
  auto p=packet();p.artifact_id="OFFLINE_OBSERVED_BOUNDED_TEST";
  p.simulation_domain=ContactPredictionDomain::kCanonicalSimulationExactOdometry;
  for(auto & channel:p.channels) {channel.scope=Scope::kOfflineBoundedContinuous;}
  return p;
}

TEST(ObservedStaticReceipt,ExplicitOfflineValidatorRequiredAndCannotInjectOtherPurpose)
{
  EXPECT_THROW(ContactPredictionGuard(7,Clock::kSynthetic,Purpose::kOfflineObservedBounded),std::invalid_argument);
  const ContactOfflinePredictionValidator accept=[](const auto &,std::string *){return true;};
  EXPECT_THROW(ContactPredictionGuard(7,Clock::kSynthetic,Purpose::kRuntime,{},accept),std::invalid_argument);
  EXPECT_THROW(ContactPredictionGuard(7,Clock::kSynthetic,Purpose::kOfflineKnownSynthetic,{},accept),std::invalid_argument);
}

TEST(ObservedStaticReceipt,ValidatedBoundedInputStillHasNoRuntimeQualification)
{
  auto p=bounded_packet();int validations=0;
  ContactPredictionGuard g(7,Clock::kSynthetic,Purpose::kOfflineObservedBounded,{},
    [&](const auto & candidate,std::string *){++validations;return candidate.artifact_id==p.artifact_id;});
  ASSERT_EQ(g.ingest(p,1000.),Status::kAccepted);EXPECT_EQ(validations,1);
  const auto r=g.prepare(use(g,p));ASSERT_EQ(r.status,Status::kAccepted)<<r.reason;
  EXPECT_FALSE(r.runtime_qualified);EXPECT_FALSE(r.statistical_prediction_set_used);
}

TEST(ObservedStaticReceipt,ReceiptFailureAndExceptionClearPreviousPacket)
{
  auto p=bounded_packet();bool valid=true,throws=false;
  ContactPredictionGuard g(7,Clock::kSynthetic,Purpose::kOfflineObservedBounded,{},
    [&](const auto &,std::string * reason){
      if(throws) {throw std::runtime_error("receipt reader failed");}
      if(!valid&&reason) {*reason="packet differs from verified current receipt";}
      return valid;
    });
  ASSERT_EQ(g.ingest(p,1000.),Status::kAccepted);
  ++p.sequence;valid=false;
  EXPECT_EQ(g.ingest(p,1000.),Status::kScopeNotQualified);
  absent(g.prepare(use(g,p)),Status::kNoPrediction);
  ++p.sequence;valid=true;throws=true;
  EXPECT_EQ(g.ingest(p,1000.),Status::kScopeNotQualified);
  absent(g.prepare(use(g,p)),Status::kNoPrediction);
}

TEST(ObservedStaticReceipt,StatisticalProofAndKnownScopeCannotBeRelabeled)
{
  auto p=bounded_packet();
  ContactPredictionGuard g(7,Clock::kSynthetic,Purpose::kOfflineObservedBounded,{},
    [](const auto &,std::string *){return true;});
  p.simulation_derived_proof_sha256=ContactPredictionGuard::kSelectedProcessNoiseDerivedProofSha256;
  EXPECT_EQ(g.ingest(p,1000.),Status::kScopeNotQualified);
  ++p.sequence;p.simulation_derived_proof_sha256.clear();
  for(auto & c:p.channels) {c.scope=Scope::kKnownSyntheticDeterministic;}
  EXPECT_EQ(g.ingest(p,1000.),Status::kScopeNotQualified);
}

TEST(ObservedStaticReceipt,ActualDeliveryPreservesSourceClockAndOriginalAgeGate)
{
  auto p=bounded_packet();p.maximum_observation_age_s=p.maximum_transport_age_s=0.;
  const auto before=observed_static_offline::receipt_detail::identity(p);
  observed_static_offline::apply_delivery(p,{{"publish_time_s",1000.010},{"receive_time_s",1000.012}});
  auto after=observed_static_offline::receipt_detail::identity(p);
  EXPECT_DOUBLE_EQ(p.observation_time_s,1000.);EXPECT_DOUBLE_EQ(p.origin_time_s,1000.);
  EXPECT_DOUBLE_EQ(p.publish_time_s,1000.010);EXPECT_DOUBLE_EQ(p.receive_time_s,1000.012);
  after["publish"]=before["publish"];after["receive"]=before["receive"];EXPECT_EQ(after,before);
  ContactPredictionGuard g(7,Clock::kSynthetic,Purpose::kOfflineObservedBounded,{},
    [](const auto &,std::string *){return true;});
  EXPECT_EQ(g.ingest(p,1000.012),Status::kStale);
  const auto unchanged=observed_static_offline::receipt_detail::identity(p);
  for(const auto & times:std::vector<observed_static_offline::Json>{
      {{"publish_time_s",999.999},{"receive_time_s",1000.}},
      {{"publish_time_s",1000.012},{"receive_time_s",1000.011}}}) {
    EXPECT_THROW(observed_static_offline::apply_delivery(p,times),std::runtime_error);
    EXPECT_EQ(observed_static_offline::receipt_detail::identity(p),unchanged);
  }
}
}
}

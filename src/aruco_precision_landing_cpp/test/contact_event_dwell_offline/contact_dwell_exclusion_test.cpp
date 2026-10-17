// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "../contact_postcapture_offline/contact_postcapture_evaluator.hpp"
using namespace aruco_precision_landing_cpp;
TEST(ContactDwellExclusion, InternalViolationDefeatsOneHundredQuietMacroEndpoints)
{
  PostcaptureDwellExclusion evidence(0.);double sampled=0.;
  for(int k=1;k<=100;++k){
    if(k==51){ASSERT_TRUE(evidence.observe(.0505,false));}
    ASSERT_TRUE(evidence.observe(k*.001,true));sampled+=.001;
  }
  ASSERT_GE(sampled,.10-1e-12);const auto bound=evidence.upper_bound_s(.1);ASSERT_TRUE(bound);
  EXPECT_GE(*bound,.0505);EXPECT_LT(*bound,.1);
}
TEST(ContactDwellExclusion, AllQuietOrUnknownCannotProveContinuousSuccess)
{
  PostcaptureDwellExclusion evidence(0.);
  ASSERT_TRUE(evidence.observe(.02,true));ASSERT_TRUE(evidence.observe(.05,std::nullopt));
  const auto bound=evidence.upper_bound_s(.11);ASSERT_TRUE(bound);EXPECT_GE(*bound,.11);
}
TEST(ContactDwellExclusion, NonalignedTimesIncludeBothDomainEdges)
{
  PostcaptureDwellExclusion evidence(1.);ASSERT_TRUE(evidence.observe(1.,false));
  ASSERT_TRUE(evidence.observe(1.037,false));ASSERT_TRUE(evidence.observe(1.081,true));
  ASSERT_TRUE(evidence.observe(1.103,false));const auto bound=evidence.upper_bound_s(1.16);ASSERT_TRUE(bound);
  EXPECT_GE(*bound,1.103-1.037);EXPECT_LT(*bound,.1);
  PostcaptureDwellExclusion exact(0.);ASSERT_TRUE(exact.observe(.1,false));
  ASSERT_TRUE(exact.upper_bound_s(.1));EXPECT_GE(*exact.upper_bound_s(.1),.1);
}
TEST(ContactDwellExclusion, InvalidTimePermanentlyInvalidatesEvidence)
{
  for(double invalid:std::array<double,4>{-1.,NAN,INFINITY,-INFINITY}){
    PostcaptureDwellExclusion a(0.);EXPECT_FALSE(a.observe(invalid,false));EXPECT_FALSE(a.upper_bound_s(1.));
    PostcaptureDwellExclusion b(invalid);EXPECT_FALSE(b.upper_bound_s(1.));
  }
  PostcaptureDwellExclusion reversed(0.);ASSERT_TRUE(reversed.observe(.05,false));
  EXPECT_FALSE(reversed.observe(.04,false));EXPECT_FALSE(reversed.upper_bound_s(.2));
  PostcaptureDwellExclusion duplicate(0.);ASSERT_TRUE(duplicate.observe(.05,false));
  EXPECT_FALSE(duplicate.observe(.05,false));EXPECT_FALSE(duplicate.upper_bound_s(.2));
}
TEST(ContactDwellExclusion, OriginalQuietConditionsAndNonfiniteUnknown)
{
  PostcaptureEvaluation e;TerminalNominalParameters m;m.deck_half_length_x_m=m.deck_half_width_y_m=1.;
  for(int k=0;k<4;++k){e.rho[k].setZero();e.relative_velocity[k].setZero();}
  e.normal_force_n.setConstant(.025);e.original.attitude_error_rad.setZero();e.original.angular_rate_error_deck_radps.setZero();
  EXPECT_EQ(ContactPostcaptureEvaluator::sampled_quiet(true,e,m),true);
  EXPECT_EQ(ContactPostcaptureEvaluator::sampled_quiet(false,e,m),false);
  auto x=e;x.rho[0].z()=.003;EXPECT_EQ(ContactPostcaptureEvaluator::sampled_quiet(true,x,m),false);
  x=e;x.relative_velocity[0].z()=.02;EXPECT_EQ(ContactPostcaptureEvaluator::sampled_quiet(true,x,m),false);
  x=e;x.normal_force_n[0]=NAN;EXPECT_FALSE(ContactPostcaptureEvaluator::sampled_quiet(true,x,m));
}
TEST(ContactDwellExclusion, EmptyDomainAndInvalidFinishNeverAuthorizeAnything)
{
  PostcaptureDwellExclusion evidence(0.);ASSERT_TRUE(evidence.upper_bound_s(.09));
  EXPECT_GE(*evidence.upper_bound_s(.09),.09);EXPECT_FALSE(evidence.upper_bound_s(-1.));
  ASSERT_TRUE(evidence.observe(.2,true));EXPECT_FALSE(evidence.upper_bound_s(.1));
  EXPECT_FALSE(evidence.upper_bound_s(NAN));
}

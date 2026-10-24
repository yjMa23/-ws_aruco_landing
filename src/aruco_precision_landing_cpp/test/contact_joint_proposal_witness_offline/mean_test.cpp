// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "mean.hpp"
#include <gtest/gtest.h>
#include <xmmintrin.h>
using namespace aruco_precision_landing_cpp::joint_proposal_witness_offline;
namespace
{
Problem problem() {return {2,{1.,0.},{.5}};}
Clock::time_point deadline() {return Clock::now()+std::chrono::seconds(2);}
}
TEST(ProposalMean, NumericEndpointsCanGiveStrictOriginalMean) {
  const auto p=problem();const auto r=certify_mean(p,p,{{.5000000001,0.},{.4999999999,0.}},true,deadline());
  ASSERT_TRUE(r.valid)<<r.reason;EXPECT_EQ(r.point[0],.5);EXPECT_EQ(r.maximum_residual.hi,0.);
}
TEST(ProposalMean, CurrentRhsMustBeCheckedAgain) {
  const auto p=problem();auto target=p;target.b[0]=.2;const auto r=certify_mean(p,target,{{.4,0.},{.2,0.}},true,deadline());
  EXPECT_FALSE(r.valid);EXPECT_GT(r.maximum_residual.hi,0.);EXPECT_EQ(r.point[0],.4/2.+.2/2.);
}
TEST(ProposalMean, ExactUnitboxBoundaryIsCertifiedWithoutClipping) {
  const auto p=problem();const auto r=certify_mean(p,p,{{.3,1.},{.1,1.}},true,deadline());EXPECT_TRUE(r.valid);EXPECT_EQ(r.point[1],1.);
  const auto bad=certify_mean(p,p,{{.3,1.0000000001},{.1,1.0000000001}},true,deadline());EXPECT_FALSE(bad.valid);
}
TEST(ProposalMean, OriginalQueryFailureIsNotRepairedByNewPoint) {
  const auto p=problem();const auto r=certify_mean(p,p,{{.3,0.},{.1,0.}},false,deadline());EXPECT_FALSE(r.valid);EXPECT_EQ(r.reason,"ORIGINAL_QUERY_FAILURE");
}
TEST(ProposalMean, MissingOrNonfiniteProposalRejected) {
  const auto p=problem();EXPECT_FALSE(certify_mean(p,p,{{.3,0.}},true,deadline()).valid);
  EXPECT_FALSE(certify_mean(p,p,{{},{.1,0.}},true,deadline()).valid);
  EXPECT_FALSE(certify_mean(p,p,{{std::numeric_limits<double>::infinity(),0.},{.1,0.}},true,deadline()).valid);
}
TEST(ProposalMean, ExpiredAndChangedRoundingRejected) {
  const auto p=problem();EXPECT_FALSE(certify_mean(p,p,{{.3,0.},{.1,0.}},true,Clock::now()).valid);
  const auto old=_mm_getcsr();_mm_setcsr(old|0x2000);const auto r=certify_mean(p,p,{{.3,0.},{.1,0.}},true,deadline());_mm_setcsr(old);EXPECT_FALSE(r.valid);
}
TEST(ProposalMean, HarmonicFourProposalsKeepAllSevenCoordinates) {
  Problem p{7,{}, {}};const auto r=certify_mean(p,p,{{.2,.1,.2,.3,.4,.5,.6},{.4,.1,.2,.3,.4,.5,.6},{.6,.1,.2,.3,.4,.5,.6},{.8,.1,.2,.3,.4,.5,.6}},true,deadline());
  EXPECT_TRUE(r.valid);ASSERT_EQ(r.point.size(),7u);EXPECT_EQ(r.point[6],.6);EXPECT_EQ(r.point[0],.5);
}

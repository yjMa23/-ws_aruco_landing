// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "joint_support.hpp"
#include <gtest/gtest.h>
#include <cfenv>
#include <cmath>
#include <limits>

namespace aruco_precision_landing_cpp::primal_stream_offline::detail
{
double strict_phase_bound(const n::Problem &,const std::vector<double> &);
}
namespace
{
namespace p=aruco_precision_landing_cpp::primal_stream_offline;
using p::n::Problem;
Problem box(double radius)
{return {2,{1.,0.,-1.,0.,0.,1.,0.,-1.},{radius,radius,radius,radius}};}
Problem observations(int columns)
{
  Problem out;out.columns=columns;
  for(int k=0;k<(columns==2?3:4);++k) {
    std::vector<double> row(columns);
    if(columns==2) {row[0]=1.;row[1]=k;}else {row[k]=1.;}
    out.a.insert(out.a.end(),row.begin(),row.end());
    for(double value:row) {out.a.push_back(-value);}out.b.push_back(4.);out.b.push_back(4.);
  }return out;
}
TEST(JointPhase, CausalQRUsesGivenRowsAndOwnsNormalizedPoint)
{
  auto affine=observations(2);const auto result=p::make_candidate(affine,{0,2,4},{.25,-.25,-.75});
  ASSERT_EQ(result.rank,2);ASSERT_EQ(result.point.size(),2u);
  EXPECT_NEAR(result.point[0],.25,1e-14);EXPECT_NEAR(result.point[1],-.5,1e-14);EXPECT_GE(result.total_s,0.);
  affine.a.assign(affine.a.size(),0.);EXPECT_NEAR(result.point[1],-.5,1e-14);
  const auto harmonic=p::make_candidate(observations(7),{0,2,4,6},{.1,.2,.3,.4});
  ASSERT_EQ(harmonic.rank,4);ASSERT_EQ(harmonic.point.size(),7u);
  for(int j=0;j<4;++j) {EXPECT_NEAR(harmonic.point[j],.1*(j+1),1e-14);}
  for(int j=4;j<7;++j) {EXPECT_EQ(harmonic.point[j],0.);}
}
TEST(JointPhase, RankFailureAndOutsideBoxAreNotRepaired)
{
  const Problem rank_deficient{2,{1.,1.,1.,1.,1.,1.},{1.,1.,1.}};
  const auto failed=p::make_candidate(rank_deficient,{0,1},{0.,0.});
  EXPECT_LT(failed.rank,2);EXPECT_TRUE(failed.point.empty());
  const auto outside=p::make_candidate(observations(2),{0,2,4},{2.,2.,2.});
  ASSERT_EQ(outside.point.size(),2u);EXPECT_GT(outside.point[0],1.);EXPECT_FALSE(p::interval_feasible(box(4.),outside.point));
}
TEST(JointPhase, RejectsInvalidQRInputsAndCompleteProblems)
{
  const auto problem=observations(2);
  EXPECT_THROW(p::make_candidate(problem,{0,0},{0.,0.}),std::invalid_argument);
  EXPECT_THROW(p::make_candidate(problem,{2,0},{0.,0.}),std::invalid_argument);
  EXPECT_THROW(p::make_candidate(problem,{-1,2},{0.,0.}),std::invalid_argument);
  EXPECT_THROW(p::make_candidate(problem,{0,6},{0.,0.}),std::invalid_argument);
  EXPECT_THROW(p::make_candidate(problem,{0},{0.}),std::invalid_argument);
  EXPECT_THROW(p::make_candidate(problem,{0,2},{0.}),std::invalid_argument);
  EXPECT_THROW(p::make_candidate(problem,{0,2},{0.,INFINITY}),std::invalid_argument);
  auto invalid=problem;invalid.a[0]=NAN;EXPECT_THROW(p::make_candidate(invalid,{0,2},{0.,0.}),std::invalid_argument);
  invalid=problem;invalid.a.pop_back();EXPECT_THROW(p::interval_feasible(invalid,{0.,0.}),std::invalid_argument);
  invalid=problem;invalid.columns=3;EXPECT_THROW(p::interval_feasible(invalid,{0.,0.,0.}),std::invalid_argument);
  EXPECT_THROW(p::interval_feasible(problem,{0.}),std::invalid_argument);
  EXPECT_THROW(p::interval_feasible(problem,{0.,NAN}),std::invalid_argument);
}
TEST(JointPhase, FullRowsAndBoxRequireStrictOutwardProof)
{
  EXPECT_TRUE(p::interval_feasible(box(.5),{.1,.1}));
  EXPECT_FALSE(p::interval_feasible(box(.5),{.6,0.}));
  EXPECT_FALSE(p::interval_feasible(box(.5),{.5,0.}));
  EXPECT_FALSE(p::interval_feasible(box(.5),{.5+5e-10,0.}));
  EXPECT_FALSE(p::interval_feasible(box(4.),{1.01,0.}));
  const Problem overflow{2,{1e308,1e308},{1e308}};
  EXPECT_FALSE(p::interval_feasible(overflow,{1.,1.}));
  const int rounding=std::fegetround();std::fesetround(FE_UPWARD);
  EXPECT_THROW(p::interval_feasible(box(.5),{0.,0.}),std::runtime_error);std::fesetround(rounding);
}
TEST(JointPhase, CertifiedLSRunsNoBackendAndFabricatesNoDelta)
{
  const auto result=p::phase(box(.5),p::Candidate{{.1,.1},2,0.});
  EXPECT_EQ(result.state,1);EXPECT_TRUE(result.ls_certified);EXPECT_FALSE(result.backend_attempted);EXPECT_FALSE(result.retry_attempted);
  EXPECT_EQ(result.reason,"LS_CERTIFIED_NONEMPTY");EXPECT_EQ(result.backend.status,-1);
  EXPECT_TRUE(std::isnan(result.bound));EXPECT_TRUE(result.weights.empty());EXPECT_GE(result.total_s,0.);
}
TEST(JointPhase, StrictFarkasRejectsAnyNegativeOrDamagedMultiplier)
{
  const Problem empty{2,{1.,0.,-1.,0.},{-.25,-.25}};
  EXPECT_GT(p::detail::strict_phase_bound(empty,{.5,.5}),1e-10);
  EXPECT_TRUE(std::isnan(p::detail::strict_phase_bound(empty,{.5,-1e-20})));
  EXPECT_TRUE(std::isnan(p::detail::strict_phase_bound(empty,{.5,INFINITY})));
  EXPECT_TRUE(std::isnan(p::detail::strict_phase_bound(empty,{.5,NAN})));
  EXPECT_TRUE(std::isnan(p::detail::strict_phase_bound(empty,{.5})));
  EXPECT_TRUE(std::isnan(p::detail::strict_phase_bound(empty,{0.,0.})));
  EXPECT_LE(p::detail::strict_phase_bound(box(.5),{.25,.25,.25,.25}),0.);
}
TEST(JointPhaseNative, ControlReallyExecutesOriginalPhase)
{
  const auto result=p::phase(box(.5),p::Candidate{{.1,.1},2,0.},true);
  EXPECT_TRUE(result.backend_attempted);EXPECT_FALSE(result.ls_certified);EXPECT_EQ(result.state,1);
  EXPECT_EQ(result.backend.status,0);ASSERT_EQ(result.backend.primal.size(),3u);
  EXPECT_TRUE(p::interval_feasible(box(.5),result.point));EXPECT_TRUE(std::isnan(result.bound));
  EXPECT_GE(result.total_s,result.backend.total_s);
}
TEST(JointPhaseNative, InfeasibleOriginalRowsNeedPositiveStrictCertificate)
{
  const Problem empty{2,{1.,0.,-1.,0.,0.,1.,0.,-1.},{-.25,-.25,.5,.5}};
  const auto result=p::phase(empty,p::Candidate{{0.,0.},2,0.});
  EXPECT_TRUE(result.backend_attempted);EXPECT_FALSE(result.ls_certified);EXPECT_EQ(result.state,-1);
  ASSERT_EQ(result.weights.size(),empty.b.size());
  for(double value:result.weights) {EXPECT_GE(value,0.);EXPECT_TRUE(std::isfinite(value));}
  EXPECT_GT(result.bound,1e-10);EXPECT_DOUBLE_EQ(result.bound,p::detail::strict_phase_bound(empty,result.weights));
}
TEST(JointPhaseNative, UnprovedBoundaryRemainsUnknown)
{
  const Problem boundary{2,{1.,0.,-1.,0.,0.,1.,0.,-1.},{0.,0.,.5,.5}};
  const auto result=p::phase(boundary,p::Candidate{{0.,0.},2,0.});
  EXPECT_TRUE(result.backend_attempted);EXPECT_EQ(result.state,0);EXPECT_FALSE(result.ls_certified);
  EXPECT_EQ(result.reason,"UNKNOWN_NO_STRICT_PHASE_CERTIFICATE");EXPECT_TRUE(result.point.empty());
  EXPECT_TRUE(result.weights.empty());EXPECT_TRUE(std::isnan(result.bound));
}
}

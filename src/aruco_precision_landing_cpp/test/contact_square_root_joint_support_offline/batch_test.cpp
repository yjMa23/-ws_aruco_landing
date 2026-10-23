// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "batch.hpp"
#include <gtest/gtest.h>
#include <cfenv>
#include <cmath>
#include <limits>

namespace b=aruco_precision_landing_cpp::square_root_joint_support_offline;
namespace
{
auto deadline() {return b::Clock::now()+std::chrono::seconds(10);}
b::Problem box(int n,double radius=.5)
{
  b::Problem p;p.columns=n;
  for(int j=0;j<n;++j) {for(int sign:{1,-1}) {
    for(int k=0;k<n;++k) {p.a.push_back(k==j?sign:0.);}p.b.push_back(radius);
  }}return p;
}
TEST(BatchInterior,AnalyticBoxMultiDirectionAndFusedPhase)
{
  for(int n:{2,7}) {
    b::Batch engine;engine.synchronize(box(n),1,"coordinates",deadline());std::vector<std::vector<double>> qs;
    for(int j=0;j<n;++j) {for(int sign:{1,-1}) {std::vector<double> q(n);q[j]=sign;qs.push_back(q);}}
    auto r=engine.solve(qs,true,1,deadline());ASSERT_TRUE(r.valid)<<r.reason;EXPECT_EQ(r.phase.state,1);EXPECT_FALSE(r.phase.solved);
    ASSERT_EQ(r.supports.size(),qs.size());
    for(auto & s:r.supports) {EXPECT_TRUE(s.valid)<<s.reason;EXPECT_GE(s.upper.hi,.5);EXPECT_LE(s.upper.hi-.5,1e-9);EXPECT_LE(s.lower.lo,.5);
      EXPECT_EQ(s.weights.size(),4*n);for(double w:s.weights) {EXPECT_GT(w,0.);}}
  }
}
TEST(BatchInterior,NoncentralStrictPointComesFromActualSupport)
{
  auto p=box(2);p.b[1]=-.1;b::Batch engine;engine.synchronize(p,1,"coordinates",deadline());
  auto r=engine.solve({{1.,1.},{-1.,0.}},true,1,deadline());ASSERT_TRUE(r.valid)<<r.reason;
  EXPECT_EQ(r.phase.method,"WITNESS_POOL");EXPECT_FALSE(r.phase.solved);EXPECT_GE(r.phase.point[0],.1);
}
TEST(BatchInterior,PhaseWithoutSupportProvesNonemptyAndEmpty)
{
  for(bool empty:{false,true}) {
    auto p=box(2);p.b[1]=empty?-.75:-.1;b::Batch engine;engine.synchronize(p,1,"coordinates",deadline());
    auto r=engine.solve({},true,1,deadline());EXPECT_EQ(r.valid,!empty)<<r.reason;EXPECT_TRUE(r.phase.solved);EXPECT_EQ(r.phase.state,empty?-1:1);
    if(empty) {EXPECT_GT(r.phase.lower.lo,1e-10);EXPECT_EQ(r.reason,"PHASE_EMPTY");}
  }
}
TEST(BatchInterior,ScaledRowsStillUseOriginalCertificate)
{
  auto p=box(2);for(int r=0;r<4;++r) {const double scale=r%2?1e-6:1e6;p.b[r]*=scale;for(int j=0;j<2;++j) {p.a[2*r+j]*=scale;}}
  b::Batch engine;engine.synchronize(p,1,"coordinates",deadline());auto r=engine.solve({{1.,-1.}},true,1,deadline());
  ASSERT_TRUE(r.valid)<<r.reason;EXPECT_GE(r.supports[0].upper.hi,1.);EXPECT_LE(r.supports[0].upper.hi-1.,1e-9);
}
TEST(BatchInterior,ZeroDirectionCannotProveEmptyModelNonempty)
{
  auto p=box(2);p.b[1]=-.75;b::Batch engine;engine.synchronize(p,1,"coordinates",deadline());auto r=engine.solve({{0.,0.}},true,1,deadline());
  EXPECT_FALSE(r.valid);EXPECT_EQ(r.phase.state,-1);ASSERT_EQ(r.supports.size(),1u);EXPECT_EQ(r.supports[0].reason,"ZERO_DIRECTION");
}
TEST(BatchInterior,ChangedRhsMustRecheckRetainedPoint)
{
  b::Batch engine;engine.synchronize(box(2),1,"coordinates",deadline());ASSERT_TRUE(engine.solve({{1.,1.}},true,1,deadline()).valid);
  auto p=box(2);p.b[0]=-.75;engine.synchronize(p,2,"coordinates",deadline());auto r=engine.solve({},true,2,deadline());
  EXPECT_FALSE(r.valid);EXPECT_EQ(r.phase.state,-1);EXPECT_TRUE(r.phase.solved);
}
TEST(BatchInterior,CoordinatesDiscardOldGuess)
{
  b::Batch engine;engine.synchronize(box(2),1,"one",deadline());ASSERT_TRUE(engine.solve({{1.,1.}},true,1,deadline()).valid);
  engine.synchronize(box(2),2,"two",deadline());auto r=engine.solve({},true,2,deadline());ASSERT_TRUE(r.valid);EXPECT_EQ(r.phase.point,std::vector<double>({0.,0.}));
}
TEST(BatchInterior,InvalidDirectionDeadlineAndStaleInvalidateThenHigherVersionRestores)
{
  for(int failure:{0,1,2,3}) {
    b::Batch engine;engine.synchronize(box(2),1,"coordinates",deadline());auto qs=std::vector<std::vector<double>>{{1.,0.}};
    if(failure==0) {qs[0][0]=std::numeric_limits<double>::quiet_NaN();}if(failure==3) {qs.assign(21,{1.,0.});}
    auto r=engine.solve(qs,true,failure==2?0:1,failure==1?b::Clock::now():deadline());EXPECT_FALSE(r.valid);
    EXPECT_FALSE(engine.solve({{1.,0.}},true,1,deadline()).valid);
    engine.synchronize(box(2),2,"coordinates",deadline());EXPECT_TRUE(engine.solve({{1.,0.}},true,2,deadline()).valid);
  }
}
TEST(BatchInterior,MalformedAndOutOfOrderSynchronizationReject)
{
  b::Batch engine;auto p=box(2);engine.synchronize(p,1,"coordinates",deadline());
  EXPECT_THROW(engine.synchronize(p,1,"coordinates",deadline()),std::invalid_argument);
  EXPECT_FALSE(engine.solve({{1.,0.}},true,1,deadline()).valid);
  p.a[0]=std::numeric_limits<double>::infinity();EXPECT_THROW(engine.synchronize(p,2,"coordinates",deadline()),std::invalid_argument);
  EXPECT_THROW(engine.synchronize(box(2),2,"coordinates",deadline()),std::invalid_argument);
  engine.synchronize(box(2),3,"coordinates",deadline());EXPECT_TRUE(engine.solve({{1.,0.}},true,3,deadline()).valid);
}
TEST(BatchInterior,BoundaryOnlySetFailsClosed)
{
  auto p=box(2);p.b[0]=p.b[1]=0.;b::Batch engine;engine.synchronize(p,1,"coordinates",deadline());
  auto r=engine.solve({},true,1,deadline());EXPECT_FALSE(r.valid);EXPECT_NE(r.phase.state,-1);
}
TEST(BatchInterior,UnitBoxOnlyAndZeroStillRequireFullPoint)
{
  b::Problem p;p.columns=2;b::Batch engine;engine.synchronize(p,1,"box_only",deadline());
  auto r=engine.solve({{1.,0.},{0.,0.}},true,1,deadline());ASSERT_TRUE(r.valid)<<r.reason;
  EXPECT_EQ(r.phase.state,1);EXPECT_GE(r.supports[0].upper.hi,1.);EXPECT_LE(r.supports[0].upper.hi-1.,1e-9);
}
TEST(BatchInterior,RoundingModeShapeAndEmptyBatchReject)
{
  b::Batch engine;auto p=box(2);const int old=std::fegetround();ASSERT_EQ(std::fesetround(FE_UPWARD),0);
  EXPECT_THROW(engine.synchronize(p,1,"coordinates",deadline()),std::runtime_error);ASSERT_EQ(std::fesetround(old),0);
  p.a.pop_back();EXPECT_THROW(engine.synchronize(p,2,"coordinates",deadline()),std::invalid_argument);
  engine.synchronize(box(2),3,"coordinates",deadline());EXPECT_FALSE(engine.solve({},false,3,deadline()).valid);
  engine.synchronize(box(2),4,"coordinates",deadline());EXPECT_FALSE(engine.solve({{1.}},true,4,deadline()).valid);
}
TEST(BatchInterior,ExpiredSynchronizationConsumesVersion)
{
  b::Batch engine;EXPECT_THROW(engine.synchronize(box(2),1,"coordinates",b::Clock::now()),std::runtime_error);
  EXPECT_THROW(engine.synchronize(box(2),1,"coordinates",deadline()),std::invalid_argument);
  engine.synchronize(box(2),2,"coordinates",deadline());EXPECT_TRUE(engine.solve({{1.,0.}},true,2,deadline()).valid);
}
TEST(BatchInterior,NumericalFailureRetainsObligationAndRequiresNewRevisionToRecover)
{
  b::Batch engine;engine.synchronize(box(2),1,"coordinates",deadline());
  auto failed=engine.solve({{1e308,0.}},true,1,deadline());ASSERT_FALSE(failed.valid);ASSERT_EQ(failed.supports.size(),1u);
  EXPECT_EQ(failed.reason,"SUPPORT_FAILURE");EXPECT_FALSE(failed.supports[0].valid);EXPECT_FALSE(failed.supports[0].reason.empty());
  EXPECT_EQ(failed.supports[0].point.size(),2u);EXPECT_EQ(failed.supports[0].weights.size(),8u);
  EXPECT_FALSE(engine.solve({{1.,0.}},true,1,deadline()).valid);
  engine.synchronize(box(2),2,"coordinates",deadline());EXPECT_TRUE(engine.solve({{1.,0.}},true,2,deadline()).valid);
}
}

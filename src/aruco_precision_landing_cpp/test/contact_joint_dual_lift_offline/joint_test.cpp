// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "batch.hpp"
#include "lift.hpp"
#include <gtest/gtest.h>
#include <limits>
#include <cfenv>
#include <xmmintrin.h>
namespace b=aruco_precision_landing_cpp::joint_dual_lift_offline;
namespace
{
auto deadline() {return b::Clock::now()+std::chrono::seconds(10);}
b::Problem box(int n)
{
  b::Problem p;p.columns=n;for(int j=0;j<n;++j) {for(int sign:{1,-1}) {
    for(int k=0;k<n;++k) {p.a.push_back(k==j?sign:0.);}p.b.push_back(.5);
  }}return p;
}
std::vector<b::Query> future(int n,bool crossing=false)
{
  std::vector<b::Query> out;for(int k=0;k<7;++k) {
    std::vector<double> q(n,1.);q[1]=crossing?(k-3)*.1:1.+k*.01;
    out.push_back({q,true,0,1,.1+.01*k});
  }return out;
}
TEST(Joint,LiftSolvesOriginalTransposeAndRetainsNegativeInsteadOfClipping)
{
  for(int n:{2,7}) {
    b::Matrix g=b::Matrix::Zero(2*n,n);for(int j=0;j<n;++j) {g(2*j,j)=1.;g(2*j+1,j)=-1.;}
    auto s=b::Vector::Ones(2*n);b::DualLift lift(g,s,s,deadline());
    for(double scale:{.3,8.}) {b::Vector q=b::Vector::Constant(n,scale),w=lift.weights(q,deadline());
      EXPECT_LT((g.transpose()*w-q).lpNorm<Eigen::Infinity>(),1e-12);if(scale==8.) {EXPECT_LT(w.minCoeff(),0.);}}
  }
}
TEST(Joint,FixedMedianOneAnchorCoversSharedFaceForN2AndN7)
{
  for(int n:{2,7}) {
    b::Batch engine;engine.synchronize(box(n),1,"c",deadline());auto r=engine.solve(future(n),true,1,deadline());
    ASSERT_TRUE(r.valid)<<r.reason;EXPECT_EQ(r.anchor_query_ids,std::vector<int>({3}));EXPECT_EQ(r.nonzero_anchors,1);EXPECT_EQ(r.transfer_attempts,6);
    for(int k=0;k<7;++k) {EXPECT_TRUE(r.supports[k].valid)<<r.supports[k].reason;EXPECT_EQ(r.supports[k].transferred,k!=3);EXPECT_EQ(r.supports[k].anchor_query_id,3);}
  }
}
TEST(Joint,CrossingSupportFacesRejectsWithoutAdditionalAnchorOrFallback)
{
  b::Batch engine;engine.synchronize(box(2),1,"c",deadline());auto r=engine.solve(future(2,true),true,1,deadline());
  EXPECT_FALSE(r.valid);EXPECT_EQ(r.nonzero_anchors,1);EXPECT_EQ(r.transfer_attempts,6);EXPECT_EQ(r.supports.size(),7u);
  EXPECT_FALSE(engine.solve(future(2),true,1,deadline()).valid);
  engine.synchronize(box(2),2,"c",deadline());EXPECT_TRUE(engine.solve(future(2),true,2,deadline()).valid);
}
TEST(Joint,SignGroupsAndSingletonsDoNotMixUnits)
{
  auto qs=future(2);auto neg=future(2);for(auto & q:neg) {q.sign=-1;for(auto & x:q.q) {x=-x;}}
  qs.insert(qs.end(),neg.begin(),neg.end());qs.push_back({{1.,0.},false,1,1,0.});
  b::Batch engine;engine.synchronize(box(2),1,"c",deadline());auto r=engine.solve(qs,true,1,deadline());
  ASSERT_TRUE(r.valid)<<r.reason;EXPECT_EQ(r.anchor_query_ids,std::vector<int>({3,10,14}));EXPECT_EQ(r.nonzero_anchors,3);EXPECT_EQ(r.transfer_attempts,12);
}
TEST(Joint,ClockRevisionNonfiniteAndUnorderedGroupInvalidateThenRecover)
{
  for(int failure:{0,1,2,3,4}) {
    b::Batch engine;engine.synchronize(box(2),1,"c",deadline());auto qs=future(2);
    if(failure==0) {qs[0].q[0]=std::numeric_limits<double>::quiet_NaN();}
    if(failure==1) {qs[1].tau=qs[0].tau;}if(failure==2) {qs[0].derivative=1;}
    auto r=engine.solve(qs,true,failure==3?0:1,failure==4?b::Clock::now():deadline());EXPECT_FALSE(r.valid);
    EXPECT_FALSE(engine.solve(future(2),true,1,deadline()).valid);engine.synchronize(box(2),2,"c",deadline());EXPECT_TRUE(engine.solve(future(2),true,2,deadline()).valid);
  }
}
TEST(Joint,PhaseAndChangedRhsRecheckCurrentFullModel)
{
  b::Batch engine;engine.synchronize(box(2),1,"c",deadline());ASSERT_TRUE(engine.solve(future(2),true,1,deadline()).valid);
  auto p=box(2);p.b[0]=-.75;engine.synchronize(p,2,"c",deadline());auto r=engine.solve({},true,2,deadline());EXPECT_FALSE(r.valid);EXPECT_EQ(r.phase.state,-1);
  engine.synchronize(box(2),3,"new",deadline());EXPECT_TRUE(engine.solve({},true,3,deadline()).valid);
}
TEST(Joint,ZeroCannotProveEmptyAndNumericFailureRetainsAnchor)
{
  auto p=box(2);p.b[0]=-.75;b::Batch engine;engine.synchronize(p,1,"c",deadline());
  auto r=engine.solve({{{0.,0.},false,2,1,0.}},true,1,deadline());EXPECT_FALSE(r.valid);EXPECT_EQ(r.phase.state,-1);EXPECT_EQ(r.supports[0].reason,"ZERO_DIRECTION");
  engine.synchronize(box(2),2,"c",deadline());r=engine.solve({{{1e308,0.},false,0,1,0.}},true,2,deadline());EXPECT_FALSE(r.valid);ASSERT_EQ(r.supports.size(),1u);EXPECT_FALSE(r.supports[0].weights.empty());
  engine.synchronize(box(2),3,"c",deadline());EXPECT_TRUE(engine.solve(future(2),true,3,deadline()).valid);
}
TEST(Joint,InvalidShapesAndExpiredSynchronizationConsumeVersion)
{
  b::Batch engine;EXPECT_THROW(engine.synchronize(box(2),1,"c",b::Clock::now()),std::runtime_error);
  EXPECT_THROW(engine.synchronize(box(2),1,"c",deadline()),std::invalid_argument);
  engine.synchronize(box(2),2,"c",deadline());auto qs=future(2);qs[0].q.pop_back();EXPECT_FALSE(engine.solve(qs,true,2,deadline()).valid);
  engine.synchronize(box(2),3,"c",deadline());EXPECT_FALSE(engine.solve({},false,3,deadline()).valid);
}
TEST(Joint,LiftInvalidMetricRankDirectionAndDeadlineReject)
{
  auto g=b::Matrix::Identity(2,2).eval();auto s=b::Vector::Ones(2).eval();b::DualLift lift(g,s,s,deadline());
  EXPECT_THROW(lift.weights(b::Vector::Zero(1),deadline()),std::invalid_argument);
  EXPECT_THROW(lift.weights(s,b::Clock::now()),std::runtime_error);
  s[0]=0.;EXPECT_THROW(b::DualLift(g,s,s,deadline()),std::invalid_argument);
  s[0]=1.;g.setZero();EXPECT_THROW(b::DualLift(g,s,s,deadline()),std::runtime_error);
}
TEST(Joint,LiftRejectsSseOnlyRoundingChangeAndWorksAfterRestore)
{
  auto g=b::Matrix::Identity(2,2).eval();auto s=b::Vector::Ones(2).eval();b::DualLift lift(g,s,s,deadline());
  const unsigned original=_mm_getcsr();_mm_setcsr((original&~0x6000u)|0x4000u);
  EXPECT_EQ(std::fegetround(),FE_TONEAREST);
  EXPECT_THROW(b::DualLift(g,s,s,deadline()),std::runtime_error);
  EXPECT_THROW(lift.weights(s,deadline()),std::runtime_error);
  _mm_setcsr(original);EXPECT_TRUE(lift.weights(s,deadline()).allFinite());
}
}
